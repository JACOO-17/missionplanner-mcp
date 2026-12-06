"""One MAVLink reader per live session, shared by telemetry, parameter, mission, command and FTP tools."""
import math
import queue
import struct
import threading
import time
from collections import deque
from contextlib import contextmanager
from datetime import datetime, timezone

from .flightlog import DIALECT, Board, mavutil, open_link
from . import health
from . import mission as missions

M = DIALECT
TELEMETRY = {"GPS_RAW_INT", "SYS_STATUS", "VFR_HUD", "ATTITUDE", "MISSION_CURRENT", "GLOBAL_POSITION_INT",
             "NAV_CONTROLLER_OUTPUT", "POWER_STATUS", "EKF_STATUS_REPORT", "RC_CHANNELS", "SERVO_OUTPUT_RAW",
             "BATTERY_STATUS", "HOME_POSITION", "VIBRATION", "SYSTEM_TIME", "MEMINFO", "WIND",
             "RANGEFINDER", "DISTANCE_SENSOR", "AUTOPILOT_VERSION"}
# MAV_TYPE -> name used by ArduPilot parameter metadata files (Rover, Copter, Plane, Sub, ...)
VEHICLES = {1: "Plane", 2: "Copter", 3: "Copter", 4: "Heli", 5: "Tracker", 7: "Blimp", 10: "Rover", 11: "Rover",
            12: "Sub", 13: "Copter", 14: "Copter", 15: "Copter", 16: "Plane", 19: "Plane", 20: "Plane",
            21: "Plane", 22: "Plane", 23: "Plane", 24: "Plane", 25: "Plane", 29: "Copter"}
ACK_RESULTS = {v: e.name.removeprefix("MAV_RESULT_") for v, e in M.enums["MAV_RESULT"].items()}
MISSION_RESULTS = {v: e.name.removeprefix("MAV_MISSION_") for v, e in M.enums["MAV_MISSION_RESULT"].items()}


def utc_now():
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def finite(v):
    if isinstance(v, list):
        return [finite(x) for x in v]
    if isinstance(v, bytes):
        return v.hex()
    return v if not isinstance(v, float) or math.isfinite(v) else None


class Live:
    def __init__(self, port, baud):
        self.link = open_link(port, baud)
        self.port = port
        self.baud = baud
        self.target = None
        self.mav_type = None
        self.cv = threading.Condition()
        self.commands = threading.Lock()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.error = None
        self.hb = 0
        self.armed = None
        self.custom_mode = None
        self.samples = {}
        self.events = deque(maxlen=512)
        self.event_id = 0
        self.params = {}
        self.indices = {}
        self.count = 0
        self.version = 0
        self.last_index = self.last_request = self.last_list = 0
        self.gap_cursor = 0
        self.listeners = []
        self.thread.start()

    def close(self):
        self.stop.set()
        self.thread.join()
        self.link.close()

    def fresh(self):
        return bool(self.hb and not self.error and time.monotonic() - self.hb < 5)

    def require_link(self):
        if not self.fresh():
            raise ValueError(self.error or "飞控心跳已超时或尚未收到。")

    def require_disarmed(self, action):
        self.require_link()
        if self.armed:
            raise ValueError(f"飞控已解锁，请上锁后再{action}。")

    def send(self, name, *args):
        with self.cv:
            self.require_link()
            getattr(self.link.mav, name + "_send")(*args)

    @contextmanager
    def listen(self, *types):
        """Queue every message of these types from the vehicle while the block runs."""
        entry = (set(types), queue.Queue())
        with self.cv:
            self.listeners.append(entry)
        try:
            yield entry[1]
        finally:
            with self.cv:
                self.listeners.remove(entry)

    def wait(self, inbox, accept, timeout):
        """Return the first queued message accepted by accept(msg), or None at timeout."""
        end = time.monotonic() + timeout
        while (remaining := end - time.monotonic()) > 0:
            try:
                msg = inbox.get(timeout=min(remaining, .25))
            except queue.Empty:
                self.require_link()
                continue
            if accept(msg):
                return msg
        return None

    # ---------- reader thread ----------
    def refresh(self):
        self.indices.clear()
        self.params.clear()
        self.count = self.gap_cursor = 0
        self.last_index = self.last_request = self.last_list = time.monotonic()
        self.link.mav.param_request_list_send(*self.target)

    def maintain(self, now):
        if not self.fresh() or now-self.last_request < 1 or now-self.last_index < 1:
            return
        if not self.count:
            if now-self.last_request >= 5:
                self.refresh()
            return
        missing = self.count - len(self.indices)
        if not missing:
            return
        if missing > 20 and now - self.last_list >= 10:
            # The stream was cut short, e.g. the count changed mid-list when scripting added parameters
            # after a reboot. Ask for the whole list again, keeping what already arrived.
            self.link.mav.param_request_list_send(*self.target)
            self.last_list = self.last_request = now
            return
        sent = 0
        for _ in range(self.count):
            index = self.gap_cursor % self.count
            self.gap_cursor = index + 1
            if index not in self.indices:
                self.link.mav.param_request_read_send(*self.target, b"", index)
                self.last_request = now
                sent += 1
                if sent == 10:
                    break

    def run(self):
        try:
            while not self.stop.is_set():
                msg = self.link.recv_match(blocking=True, timeout=.15)
                with self.cv:
                    if msg:
                        self.consume(msg)
                    self.maintain(time.monotonic())
                    self.cv.notify_all()
        except Exception as exc:
            with self.cv:
                self.error = str(exc)
                self.cv.notify_all()

    def on_connect(self, src):
        self.target = src
        self.refresh()
        if not self.port.startswith("udpin:"):
            for group in (2, 3, 6, 10, 11, 12):  # ext status, rc, position, extra1-3
                self.link.mav.request_data_stream_send(*src, group, 2, 1)
        for message in (M.MAVLINK_MSG_ID_AUTOPILOT_VERSION, M.MAVLINK_MSG_ID_HOME_POSITION):
            self.link.mav.command_long_send(*src, M.MAV_CMD_REQUEST_MESSAGE, 0, message, 0, 0, 0, 0, 0, 0)

    def consume(self, msg):
        src = (msg.get_srcSystem(), msg.get_srcComponent())
        kind = msg.get_type()
        now = time.monotonic()
        if self.target is None:
            if kind != "HEARTBEAT" or src[1] != 1 or msg.autopilot != M.MAV_AUTOPILOT_ARDUPILOTMEGA:
                return
            self.on_connect(src)
        if kind == "RADIO_STATUS":  # SiK telemetry radios inject this under their own system ID
            data = msg.to_dict()
            data.pop("mavpackettype", None)
            self.samples[kind] = (now, data)
            return
        if src != self.target:
            return
        for types, inbox in self.listeners:
            if kind in types:
                inbox.put(msg)
        if kind == "HEARTBEAT":
            if self.hb and now - self.hb >= 5:
                self.samples.clear()
                self.on_connect(src)
            self.hb = now
            self.mav_type = msg.type
            self.armed = bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
            self.custom_mode = msg.custom_mode
            self.samples[kind] = (now, {"armed": self.armed, "mode": mavutil.mode_string_v10(msg),
                                        "custom_mode": msg.custom_mode, "system_status": msg.system_status,
                                        "vehicle_type": msg.type})
        elif kind == "STATUSTEXT":
            self.event(msg.severity, msg.text, getattr(msg, "id", 0), getattr(msg, "chunk_seq", 0))
        elif kind == "MISSION_ITEM_REACHED":
            self.event(6, f"到达航点 {msg.seq}", 0, 0)
        elif kind == "PARAM_VALUE":
            self.version += 1
            name = msg.param_id
            if self.count != msg.param_count and 0 < msg.param_count <= 32768:
                self.indices.clear()
                self.params.clear()
                self.count = msg.param_count
            self.params[name] = (self.version, msg.param_value, msg.param_type)
            if 0 <= msg.param_index < self.count:
                if self.indices.get(msg.param_index) != name:
                    self.last_index = now
                self.indices[msg.param_index] = name
        elif kind in TELEMETRY:
            data = msg.to_dict()
            data.pop("mavpackettype", None)
            if kind == "AUTOPILOT_VERSION":
                v = msg.flight_sw_version
                data = {"firmware": f"{v >> 24}.{(v >> 16) & 255}.{(v >> 8) & 255}",
                        "board_version": msg.board_version, "uid": msg.uid}
            self.samples[kind] = (now, {k: finite(v) for k, v in data.items()})

    def event(self, severity, text, message_id, chunk):
        self.event_id += 1
        self.events.append({"id": self.event_id, "utc": utc_now(), "severity": severity,
                            "text": text, "message_id": message_id, "chunk": chunk})

    # ---------- telemetry ----------
    def vehicle(self):
        return VEHICLES.get(self.mav_type, "Rover")

    def firmware(self):
        sample = self.samples.get("AUTOPILOT_VERSION")
        if sample:
            return tuple(int(x) for x in sample[1]["firmware"].split("."))
        return None

    def summary(self):
        get = lambda kind: self.samples.get(kind, (0, {}))[1]
        hb, gps, pos, hud = get("HEARTBEAT"), get("GPS_RAW_INT"), get("GLOBAL_POSITION_INT"), get("VFR_HUD")
        sys_, nav, cur, home = get("SYS_STATUS"), get("NAV_CONTROLLER_OUTPUT"), get("MISSION_CURRENT"), get("HOME_POSITION")
        ekf, bat = get("EKF_STATUS_REPORT"), get("BATTERY_STATUS")
        out = {"mode": hb.get("mode"), "armed": hb.get("armed"),
               "firmware": get("AUTOPILOT_VERSION").get("firmware")}
        if pos:
            out.update(lat=pos["lat"] / 1e7, lon=pos["lon"] / 1e7, relative_alt_m=pos["relative_alt"] / 1000,
                       heading_deg=pos["hdg"] / 100 if pos["hdg"] != 65535 else None)
        if gps:
            out["gps"] = {"fix_type": gps["fix_type"], "satellites": None if gps["satellites_visible"] == 255
                          else gps["satellites_visible"], "hdop": None if gps["eph"] == 65535 else gps["eph"] / 100}
        if hud:
            out.update(groundspeed_ms=round(hud["groundspeed"], 2), throttle_pct=hud["throttle"])
        if sys_:
            out["battery"] = {"voltage_v": None if sys_["voltage_battery"] == 65535 else sys_["voltage_battery"] / 1000,
                              "current_a": None if sys_["current_battery"] == -1 else sys_["current_battery"] / 100,
                              "remaining_pct": None if sys_["battery_remaining"] == -1 else sys_["battery_remaining"]}
            if bat and bat.get("current_consumed", -1) != -1:
                out["battery"]["consumed_mah"] = bat["current_consumed"]
        if nav:
            out["navigation"] = {"wp_dist_m": nav["wp_dist"], "target_bearing_deg": nav["target_bearing"],
                                 "xtrack_error_m": round(nav["xtrack_error"], 2)}
        if cur:
            out["mission_current_seq"] = cur["seq"]
            if "total" in cur:
                out["mission_total"] = cur["total"]
        if home and pos:
            out["home_distance_m"] = round(missions.haversine(
                (home["latitude"] / 1e7, home["longitude"] / 1e7), (out["lat"], out["lon"])), 1)
        if ekf:
            out["ekf_flags"] = ekf["flags"]
        return out

    def state(self, raw=True):
        with self.cv:
            now = time.monotonic()
            out = {"port": self.port, "system": self.target[0] if self.target else None,
                   "online": self.fresh(), "error": self.error, "utc": utc_now(), "summary": self.summary(),
                   "parameters_received": len(self.indices), "parameters_expected": self.count}
            if raw:
                out["telemetry"] = {k: {"age_s": round(now-ts, 2), **v} for k, (ts, v) in self.samples.items()}
            else:
                out["age_s"] = {k: round(now-ts, 2) for k, (ts, _) in self.samples.items()}
            return out

    def messages(self, after, severity, limit):
        with self.cv:
            page = [e for e in self.events if e["id"] > after and e["severity"] <= severity][:limit]
            return {"online": self.fresh(), "events": page,
                    "history_lost": bool(self.events and after < self.events[0]["id"]-1),
                    "cursor": page[-1]["id"] if len(page) == limit else self.event_id}

    # ---------- parameters ----------
    def complete(self):
        return bool(self.count and len(self.indices) == self.count)

    def snapshot(self):
        with self.cv:
            if not self.complete():
                raise ValueError(f"参数表尚未收齐（{len(self.indices)}/{self.count}），稍后重试。")
            return {name: self.params[name][1] for name in self.indices.values()}

    def table(self, search, offset, limit):
        with self.cv:
            rows = []
            for i, name in sorted(self.indices.items()):
                if search.upper() in name:
                    _, value, kind = self.params[name]
                    rows.append({"index": i, "name": name, "value": value if math.isfinite(value) else None, "type": kind})
            return {"online": self.fresh(), "complete": self.complete(),
                    "received": len(self.indices), "expected": self.count, "matched": len(rows),
                    "rows": rows[offset:offset+limit],
                    "next_offset": offset+limit if offset+limit < len(rows) else None}

    def read(self, name):
        self.require_link()
        version = self.version
        for _ in range(2):
            self.link.mav.param_request_read_send(*self.target, name.encode("ascii"), -1)
            self.cv.wait_for(lambda: self.error or self.params.get(name, (0,))[0] > version, timeout=2)
            self.require_link()
            if self.params.get(name, (0,))[0] > version:
                _, value, kind = self.params[name]
                return value, kind
        raise TimeoutError(f"未收到 {name} 的新值，请检查参数名及双向链路。")

    def parameter(self, name, new=None):
        with self.commands:
            return self._parameter(name.upper(), new)

    def parameters(self, values):
        """Write several parameters in order; stops at the first refusal from this side."""
        with self.commands:
            self.require_disarmed("修改参数")
            results = []
            for name, value in values.items():
                try:
                    results.append(self._parameter(name.upper(), value))
                except (ValueError, TimeoutError) as exc:
                    results.append({"name": name.upper(), "requested": value, "verified": False, "detail": str(exc)})
                    if self.armed or not self.fresh():
                        break
            return results

    def _parameter(self, name, new=None):
        with self.cv:
            old, kind = self.read(name)
            if new is None:
                return {"name": name, "value": old, "type": kind}
            if self.armed:
                raise ValueError("请在飞控上锁后修改参数。")
            if not math.isfinite(new):
                raise ValueError("参数必须是有限数值。")
            widths = {2: 8, 4: 16, 6: 32}
            if kind in widths:
                bound = 2 ** (widths[kind]-1)
                if not float(new).is_integer() or not -bound <= new < bound:
                    raise ValueError("数值超出该整数参数的范围或含小数。")
            elif kind != 9:
                raise ValueError(f"当前飞控参数类型 {kind} 不支持写入。")
            try:
                wire = struct.unpack("<f", struct.pack("<f", new))[0]
            except OverflowError as exc:
                raise ValueError("数值超出飞控支持的 float32 范围。") from exc
            if kind in widths and wire != new:
                raise ValueError("该整数不能由 MAVLink 参数协议精确传输。")
            self.require_link()
            version = self.version
            self.link.mav.param_set_send(*self.target, name.encode(), wire, kind)
            self.cv.wait_for(lambda: self.error or self.params.get(name, (0,))[0] > version, timeout=2)
            try:
                actual, actual_type = self.read(name)
            except (TimeoutError, ValueError) as exc:
                return {"name": name, "before": old, "requested": new, "verified": False,
                        "actual": None, "detail": f"已发送写入，回读失败。{exc}"}
            return {"name": name, "before": old, "requested": new, "actual": actual,
                    "verified": actual_type == kind and actual == wire, "type": actual_type}

    # ---------- commands ----------
    def command(self, cmd, params=(), timeout=3):
        """COMMAND_LONG with retries; returns the COMMAND_ACK result name."""
        p = list(params) + [0] * (7 - len(params))
        with self.listen("COMMAND_ACK") as inbox:
            for attempt in range(3):
                self.send("command_long", *self.target, cmd, attempt, *p)
                ack = self.wait(inbox, lambda m: m.command == cmd, timeout)
                if ack:
                    return ACK_RESULTS.get(ack.result, str(ack.result))
        raise TimeoutError("飞控未确认该命令，请检查双向链路。")

    def modes(self):
        return mavutil.mode_mapping_byname(self.mav_type) or {}

    def mode_name(self):
        return (mavutil.mode_mapping_bynumber(self.mav_type) or {}).get(self.custom_mode)

    def set_mode(self, mode):
        with self.commands:
            return self._set_mode(mode)

    def _set_mode(self, mode):
        self.require_link()
        mapping = self.modes()
        key = str(mode).upper()
        if key not in mapping:
            raise ValueError(f"该飞控不支持模式 {mode}，可用：{', '.join(mapping)}")
        number = mapping[key]
        mark = self.event_id
        result = self.command(M.MAV_CMD_DO_SET_MODE, (M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, number))
        with self.cv:
            self.cv.wait_for(lambda: self.error or self.custom_mode == number, timeout=3)
        out = {"mode": key, "ack": result, "confirmed_by_heartbeat": self.custom_mode == number}
        if not out["confirmed_by_heartbeat"]:
            out["current_mode"] = self.mode_name()
            out["recent_messages"] = self.since(mark)
        return out

    # ---------- guided control ----------
    def position(self):
        with self.cv:
            pos = self.samples.get("GLOBAL_POSITION_INT", (0, {}))[1]
            if not pos or (pos["lat"], pos["lon"]) == (0, 0):
                raise ValueError("还没有有效定位，等 GPS 定位后再试。")
            return pos["lat"] / 1e7, pos["lon"] / 1e7

    def guided_goto(self, lat, lon, alt, max_distance):
        """Switch to GUIDED if needed and send a position target; read the target back to confirm."""
        with self.commands:
            self.require_link()
            here = self.position()
            distance = missions.haversine(here, (lat, lon))
            if distance > max_distance:
                raise ValueError(f"目标距当前位置 {distance:.0f} m，超过 max_distance_m={max_distance:.0f}。"
                                 "确认无误后调大 max_distance_m 再试。")
            out = {"target": {"lat": lat, "lon": lon, "alt_m": alt}, "distance_m": round(distance, 1)}
            if self.mode_name() != "GUIDED":
                out["mode_change"] = self._set_mode("GUIDED")
                if not out["mode_change"]["confirmed_by_heartbeat"]:
                    out["sent"] = False
                    return out
            with self.listen("POSITION_TARGET_GLOBAL_INT") as inbox:
                for _ in range(3):
                    if self.vehicle() == "Plane":  # Plane takes guided targets as DO_REPOSITION
                        self.send("command_int", *self.target, M.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                                  M.MAV_CMD_DO_REPOSITION, 0, 0, -1, 0, 0, 0,
                                  int(round(lat * 1e7)), int(round(lon * 1e7)), alt)
                    else:
                        self.send("set_position_target_global_int", 0, *self.target,
                                  M.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, 0x0DF8,  # position only
                                  int(round(lat * 1e7)), int(round(lon * 1e7)), alt, 0, 0, 0, 0, 0, 0, 0, 0)
                    self.send("command_long", *self.target, M.MAV_CMD_REQUEST_MESSAGE, 0,
                              M.MAVLINK_MSG_ID_POSITION_TARGET_GLOBAL_INT, 0, 0, 0, 0, 0, 0)
                    echo = self.wait(inbox, lambda m: abs(m.lat_int / 1e7 - lat) < 2e-6
                                     and abs(m.lon_int / 1e7 - lon) < 2e-6, 1.5)
                    if echo:
                        break
            out.update(sent=True, mode=self.mode_name(), armed=self.armed, confirmed=bool(echo))
            if not self.armed:
                out["note"] = "目标已发送，但飞控未解锁，解锁后才会开始移动。"
            elif not echo:
                out["note"] = "飞控没有回报该目标点；用 get_live_state 看 navigation.wp_dist_m 是否接近 distance_m。"
            return out

    def change_speed(self, speed):
        with self.commands:
            self.require_link()
            ack = self.command(M.MAV_CMD_DO_CHANGE_SPEED, (1, speed, -1, 0))
            out = {"speed_ms": speed, "ack": ack, "mode": self.mode_name()}
            if ack != "ACCEPTED":
                out["note"] = "只在 AUTO、GUIDED、RTL 等自动模式下生效，请先切换模式；AUTO 中切航点后可能被航线里的 DO_CHANGE_SPEED 覆盖。"
            return out

    def resume_mission(self, seq):
        """Set the next waypoint, then AUTO: the 'go around, then rejoin the route' workflow."""
        with self.commands:
            self.require_link()
            total = self.samples.get("MISSION_CURRENT", (0, {}))[1].get("total")
            if total and seq >= total:
                raise ValueError(f"航线只有 {total} 项（含 Home），seq 应小于 {total}。")
            out = {"set_current": self._mission_set_current(seq)}
            out["mode_change"] = self._set_mode("AUTO")
            out["current_seq"] = self.samples.get("MISSION_CURRENT", (0, {}))[1].get("seq")
            out["resumed"] = out["mode_change"]["confirmed_by_heartbeat"] and out["current_seq"] == seq
            return out

    # ---------- preflight ----------
    def preflight(self):
        """Ask the autopilot to run its arming checks, collect the PreArm reasons and decode sensor health."""
        with self.commands:
            self.require_link()
            mark = self.event_id
            out = {"armed": self.armed}
            if not self.armed:
                out["ack"] = self.command(M.MAV_CMD_RUN_PREARM_CHECKS)
                time.sleep(2)  # reasons arrive as STATUSTEXT after the ACK; SYS_STATUS refreshes at 2 Hz
            with self.cv:
                reasons = [e["text"] for e in self.events if e["id"] > mark and e["text"].lower().startswith(("prearm", "arm"))]
                out.update(health.report(self.samples, time.monotonic()))
            out["prearm_failures"] = list(dict.fromkeys(reasons))
            if not self.armed:
                out["ready_to_arm"] = bool(out.get("ack") == "ACCEPTED" and not reasons and out.get("prearm_check_passed") is not False)
            out["problems"] = [*out["prearm_failures"], *out.pop("issues")]
            return out

    def since(self, mark):
        with self.cv:
            return [e["text"] for e in self.events if e["id"] > mark][-8:]

    def arm(self, arm, force=False):
        with self.commands:
            self.require_link()
            mark = self.event_id
            result = self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, (1 if arm else 0, 21196 if force else 0))
            with self.cv:
                self.cv.wait_for(lambda: self.error or self.armed == arm, timeout=3)
            out = {"requested": "arm" if arm else "disarm", "ack": result, "armed": self.armed}
            if self.armed != arm:
                time.sleep(.5)  # PreArm reasons arrive as STATUSTEXT right after the ACK
                out["recent_messages"] = self.since(mark)
            return out

    def reboot(self):
        with self.commands:
            self.require_disarmed("重启")
            return {"ack": self.command(M.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, (1,)),
                    "note": "飞控重启后会重新上报心跳，参数表将自动重新同步。"}

    def generic(self, cmd, params):
        with self.commands:
            self.require_link()
            return {"command": cmd, "ack": self.command(cmd, params)}

    # ---------- missions ----------
    def mission_download(self, kind):
        mtype = missions.TYPES[kind]
        with self.commands, self.listen("MISSION_COUNT", "MISSION_ITEM_INT", "MISSION_ITEM") as inbox:
            self.require_link()
            count = None
            for _ in range(3):
                self.send("mission_request_list", *self.target, mtype)
                reply = self.wait(inbox, lambda m: m.get_type() == "MISSION_COUNT"
                                  and getattr(m, "mission_type", 0) == mtype, 2)
                if reply:
                    count = reply.count
                    break
            if count is None:
                raise TimeoutError("飞控未返回航点数量。")
            items = []
            for seq in range(count):
                for _ in range(5):
                    self.send("mission_request_int", *self.target, seq, mtype)
                    msg = self.wait(inbox, lambda m: m.get_type().startswith("MISSION_ITEM")
                                    and m.seq == seq and getattr(m, "mission_type", 0) == mtype, 1.5)
                    if msg:
                        items.append(missions.from_message(msg))
                        break
                else:
                    raise TimeoutError(f"第 {seq} 个航点读取超时。")
            self.send("mission_ack", *self.target, M.MAV_MISSION_ACCEPTED, mtype)
            return items

    def mission_upload(self, kind, items):
        mtype = missions.TYPES[kind]
        with self.commands, self.listen("MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK") as inbox:
            self.require_link()
            auto = self.modes().get("AUTO")
            if kind == "mission" and self.armed and auto is not None and self.custom_mode == auto:
                raise ValueError("正在 AUTO 模式执行任务，请先切到 HOLD/LOITER 或上锁再上传。")
            sent, last = set(), time.monotonic()
            self.send("mission_count", *self.target, len(items), mtype)
            while True:
                msg = self.wait(inbox, lambda m: getattr(m, "mission_type", 0) == mtype, 1.5)
                if msg is None:
                    if time.monotonic() - last > 8:
                        raise TimeoutError(f"上传中断，飞控已请求 {len(sent)}/{len(items)} 项。")
                    if not sent:
                        self.send("mission_count", *self.target, len(items), mtype)
                    continue
                last = time.monotonic()
                if msg.get_type() == "MISSION_ACK":
                    result = MISSION_RESULTS.get(msg.type, str(msg.type))
                    if msg.type != M.MAV_MISSION_ACCEPTED:
                        raise ValueError(f"飞控拒绝航点：{result}（已请求 {len(sent)}/{len(items)} 项）")
                    return {"result": result, "count": len(items)}
                seq = msg.seq
                if not 0 <= seq < len(items):
                    continue
                item = items[seq]
                x, y = missions.wire(item)
                self.send("mission_item_int", *self.target, seq, item["frame"], item["command_id"],
                          0, item["autocontinue"], item["param1"], item["param2"], item["param3"],
                          item["param4"], x, y, item["alt"], mtype)
                sent.add(seq)

    def mission_clear(self, kind):
        mtype = missions.TYPES[kind]
        with self.commands, self.listen("MISSION_ACK") as inbox:
            for _ in range(3):
                self.send("mission_clear_all", *self.target, mtype)
                ack = self.wait(inbox, lambda m: getattr(m, "mission_type", 0) == mtype, 2)
                if ack:
                    return {"result": MISSION_RESULTS.get(ack.type, str(ack.type))}
            raise TimeoutError("飞控未确认清除。")

    def mission_set_current(self, seq):
        with self.commands:
            return self._mission_set_current(seq)

    def _mission_set_current(self, seq):
        self.require_link()
        current = lambda: self.samples.get("MISSION_CURRENT", (0, {}))[1].get("seq")
        for _ in range(3):
            self.send("mission_set_current", *self.target, seq)
            with self.cv:
                if self.cv.wait_for(lambda: self.error or current() == seq, timeout=2):
                    break
        return {"requested": seq, "current": current(), "confirmed": current() == seq}

    def home(self):
        with self.cv:
            home = self.samples.get("HOME_POSITION", (0, {}))[1]
            if home:
                return home["latitude"] / 1e7, home["longitude"] / 1e7, home["altitude"] / 1000
            pos = self.samples.get("GLOBAL_POSITION_INT", (0, {}))[1]
            if pos and (pos["lat"], pos["lon"]) != (0, 0):
                return pos["lat"] / 1e7, pos["lon"] / 1e7, pos["alt"] / 1000
            return None

    # ---------- FTP over the live link ----------
    @contextmanager
    def ftp(self, action="读取日志"):
        with self.commands, self.listen("FILE_TRANSFER_PROTOCOL", "HEARTBEAT") as inbox:
            self.require_disarmed(action)

            def recv(timeout):
                try:
                    return inbox.get(timeout=timeout)
                except queue.Empty:
                    return None
            yield Board(self.link, *self.target, recv=recv, lock=self.cv)
