"""One MAVLink reader per live session, shared by telemetry, parameter, mission, command and FTP tools."""
import math
import os
import queue
import struct
import threading
import time
from collections import deque
from contextlib import contextmanager
from datetime import datetime, timezone

from . import flightlog
from .flightlog import DIALECT, Board, mavutil, open_link
from . import calibration
from . import health
from . import mission as missions
from . import paramfiles
from .progress import report

M = DIALECT
TELEMETRY = {"GPS_RAW_INT", "SYS_STATUS", "VFR_HUD", "ATTITUDE", "MISSION_CURRENT", "GLOBAL_POSITION_INT",
             "NAV_CONTROLLER_OUTPUT", "POWER_STATUS", "EKF_STATUS_REPORT", "RC_CHANNELS", "SERVO_OUTPUT_RAW",
             "BATTERY_STATUS", "HOME_POSITION", "VIBRATION", "SYSTEM_TIME", "MEMINFO", "WIND",
             "RANGEFINDER", "DISTANCE_SENSOR", "AUTOPILOT_VERSION"}
# MAV_TYPE -> name used by ArduPilot parameter metadata files (Rover, Copter, Plane, Sub, ...)
VEHICLES = {1: "Plane", 2: "Copter", 3: "Copter", 4: "Heli", 5: "Tracker", 7: "Blimp", 10: "Rover", 11: "Rover",
            12: "Sub", 13: "Copter", 14: "Copter", 15: "Copter", 16: "Plane", 19: "Plane", 20: "Plane",
            21: "Plane", 22: "Plane", 23: "Plane", 24: "Plane", 25: "Plane", 29: "Copter"}
# Stream groups a ground station asks for: ext status, rc, position, extra1-3 (raw sensors and controller left off).
STREAMS = (2, 3, 6, 10, 11, 12)
# Message whose arrival rate shows each group's rate.
RATE_PROBES = {"EXT_STAT": "SYS_STATUS", "RC_CHAN": "RC_CHANNELS", "POSITION": "GLOBAL_POSITION_INT",
               "EXTRA1": "ATTITUDE", "EXTRA2": "VFR_HUD", "EXTRA3": "SYSTEM_TIME"}
# SERVOn_FUNCTION values worth naming in test results
SERVO_FUNCTIONS = {0: "Disabled", 1: "RCPassThru", 26: "GroundSteering", 70: "Throttle", 73: "ThrottleLeft",
                   74: "ThrottleRight", 89: "Mainsail", **{33 + i: f"Motor{i + 1}" for i in range(8)},
                   **{51 + i: f"RCIN{i + 1}" for i in range(16)}, 94: "Script1"}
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
    def __init__(self, port, baud, tlog=None):
        self.link = open_link(port, baud)
        self.tlog = self.logfile = None
        if tlog:
            # Telemetry log like Mission Planner's .tlog: 8-byte big-endian microsecond timestamp + packet,
            # for what arrives and what this side sends. pymavlink's own logfile skips UDP links.
            tlog.parent.mkdir(parents=True, exist_ok=True)
            self.logfile = open(tlog, "wb")
            self.link.mav.set_send_callback(self.record)
            self.tlog = tlog
        self.last_flush = time.monotonic()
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
        self.stream_hz = None   # set by set_telemetry_rate; None keeps the 2 Hz default (and leaves udpin links alone)
        self.intervals = {}     # message id -> interval in microseconds, re-sent after every reconnect
        self.magcal = {}        # compass id -> latest MAG_CAL_PROGRESS / MAG_CAL_REPORT, when seen and last changed
        self.magcal_version = 0
        self.magcal_rates = None  # message id -> interval to restore once a compass calibration ends
        self.connects = 0       # times the vehicle was (re)found: first heartbeat, link back, or a reboot seen
        self.reconnects = 0     # serial ports reopened after the USB device went away
        self.boot_epoch = None     # when the vehicle booted (monotonic seconds), to notice a reboot the link hid
        self.last_clock = self.last_stream_request = 0  # last telemetry carrying the vehicle clock; last ask for it
        self.expect_reboot_until = self.reboot_sent = 0  # a reboot we asked for: until when to expect it, sent when
        self.param_ftp = os.environ.get("MPMCP_PARAM_FTP", "1") != "0"
        self.ftp_loading = False  # a MAVFTP parameter download is running; the stream waits for it
        self.param_source = None
        self.param_files = 0    # parameter snapshots written next to the tlog
        self.param_gen = 0      # bumped by every reload, so a stale MAVFTP download is discarded
        self.rccal = None       # RC input ranges while an RC calibration runs
        self.track = deque(maxlen=5000)  # (n, lat, lon) breadcrumbs for the map, one every metre or more
        self.track_total = 0
        self.route = None       # last mission read from or written to the vehicle, for the map
        self.thread.start()

    def close(self):
        self.stop.set()
        self.thread.join()
        if self.logfile:
            self.logfile.close()
        self.link.close()

    def record(self, msg):
        log = self.logfile
        if log and msg.get_type() != "BAD_DATA":
            try:
                log.write(struct.pack(">Q", int(time.time() * 1e6) & ~3) + msg.get_msgbuf())
            except ValueError:  # closed by stop_live while a tool was still sending
                pass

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
        self.param_source = "stream"
        self.param_gen += 1
        self.ftp_loading = False
        self.link.mav.param_request_list_send(*self.target)

    def load_parameters(self):
        """Fetch the whole table as one MAVFTP file (@PARAM/param.pck), as Mission Planner does; seconds instead
        of a minute over USB and far less over a radio. Falls back to the PARAM_VALUE stream. Call with cv held."""
        if not self.param_ftp:
            self.refresh()
            return
        self.indices.clear()
        self.params.clear()
        self.count = self.gap_cursor = 0
        self.ftp_loading = True
        self.param_source = "ftp"
        self.param_gen += 1
        threading.Thread(target=self.fetch_parameter_file, args=(self.param_gen,), daemon=True).start()

    def fetch_parameter_file(self, generation):
        try:
            with self.cv:
                # on_connect asked for AUTOPILOT_VERSION; its capability bits say whether MAVFTP is there at all.
                self.cv.wait_for(lambda: "AUTOPILOT_VERSION" in self.samples or self.stop.is_set(), timeout=3)
                caps = self.samples.get("AUTOPILOT_VERSION", (0, {}))[1].get("capabilities")
            if not caps or not caps & M.MAV_PROTOCOL_CAPABILITY_FTP:
                raise ValueError("飞控未声明支持 MAVFTP")
            with self.ftp("读取参数") as board:
                data = flightlog.read_virtual(board, "@PARAM/param.pck", 40)
            table = paramfiles.parse_param_pck(data)
        except Exception as exc:
            with self.cv:
                if self.param_gen == generation and not self.stop.is_set():
                    self.ftp_loading = False
                    if self.target is not None:
                        self.refresh()
                    self.param_source = f"stream（MAVFTP 读取失败：{exc}）"
            return
        with self.cv:
            if self.param_gen != generation or self.stop.is_set():
                return
            self.version += 1
            for index, (name, value, kind) in enumerate(table["params"]):
                self.params[name] = (self.version, value, kind)
                self.indices[index] = name
            # A short file leaves gaps that maintain() requests one by one.
            self.count = max(table["total"], len(table["params"]))
            self.last_index = self.last_request = self.last_list = time.monotonic()
            self.ftp_loading = False
            self.param_source = "ftp"
            values = {name: value for name, value, _ in table["params"]}
            self.param_files += 1
            snapshot = self.tlog.with_name(f"{self.tlog.stem}-params-{self.param_files:02d}.param") if self.tlog else None
            self.cv.notify_all()
        if snapshot:
            # The tlog never sees these values as PARAM_VALUE packets; log_parameters reads this file instead.
            try:
                paramfiles.write_param_file(snapshot, values, f"parameters read over MAVFTP from {self.port} at {utc_now()}")
            except OSError:
                pass

    def maintain(self, now):
        if self.ftp_loading or not self.fresh() or now-self.last_request < 1 or now-self.last_index < 1:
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

    def serial(self):
        return not self.port.startswith(("udpin:", "tcp:"))

    def run(self):
        last_reopen = 0
        while not self.stop.is_set():
            try:
                msg = self.link.recv_match(blocking=True, timeout=.15)
            except Exception as exc:
                if not self.serial():
                    with self.cv:
                        self.error = str(exc)
                        self.cv.notify_all()
                    return
                self.recover(f"串口断开：{exc}")
                last_reopen = time.monotonic()
                continue
            with self.cv:
                if msg:
                    self.record(msg)
                    self.consume(msg)
                now = time.monotonic()
                self.maintain(now)
                self.keep_streams(now)
                if self.logfile and now - self.last_flush > 2:
                    self.logfile.flush()  # keep the tlog useful if the process is killed
                    self.last_flush = now
                self.cv.notify_all()
                # A USB autopilot that rebooted can come back under the same COM name while this handle
                # stays open but silent. Reopen the port while heartbeats are missing.
                silent = self.serial() and self.hb and now - self.hb > 6 and now - last_reopen > 5
            if silent:
                last_reopen = time.monotonic()
                self.recover("6 秒没有心跳")

    def recover(self, reason):
        """Reopen a serial port by name: a USB autopilot re-enumerates when it reboots or is re-plugged,
        and the old handle never hears from it again. Keeps trying until the port is back or stop_live."""
        with self.cv:
            self.error = f"{reason}；正在自动重连 {self.port}…"
            old = self.link
            self.cv.notify_all()
        try:
            old.close()
        except Exception:
            pass
        while not self.stop.is_set():
            try:
                link = flightlog.open_serial(self.port, self.baud)
            except (ValueError, OSError):
                self.stop.wait(1)
                continue
            with self.cv:
                self.link = link
                if self.logfile:
                    link.mav.set_send_callback(self.record)
                self.target, self.hb, self.error = None, 0, None
                self.reconnects += 1
                self.event(6, f"已重新打开 {self.port}（第 {self.reconnects} 次自动重连）", 0, 0)
                self.cv.notify_all()
            return

    def on_connect(self, src):
        self.target = src
        self.connects += 1
        self.boot_epoch = None
        self.expect_reboot_until = 0
        self.load_parameters()
        self.last_clock = time.monotonic()
        self.request_streams(src)
        for message in (M.MAVLINK_MSG_ID_AUTOPILOT_VERSION, M.MAVLINK_MSG_ID_HOME_POSITION):
            self.link.mav.command_long_send(*src, M.MAV_CMD_REQUEST_MESSAGE, 0, message, 0, 0, 0, 0, 0, 0)

    def request_streams(self, src):
        self.last_stream_request = time.monotonic()
        if self.stream_hz or not self.port.startswith("udpin:"):
            for group in STREAMS:
                self.link.mav.request_data_stream_send(*src, group, self.stream_hz or 2, 1)
        for message, interval in self.intervals.items():
            self.link.mav.command_long_send(*src, M.MAV_CMD_SET_MESSAGE_INTERVAL, 0, message, interval, 0, 0, 0, 0, 0)

    def keep_streams(self, now):
        """Heartbeats without telemetry: the vehicle rebooted and forgot the rates asked for (they are kept in RAM),
        or a radio lost the request. Ask again; the vehicle clock that then arrives also reveals the reboot."""
        if self.target and self.fresh() and now - self.last_clock > 4 and now - self.last_stream_request > 4:
            self.request_streams(self.target)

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
        elif kind in ("MAG_CAL_PROGRESS", "MAG_CAL_REPORT"):
            entry = self.magcal.setdefault(msg.compass_id, {})
            key, value = (("progress", calibration.mag_progress(msg)) if kind == "MAG_CAL_PROGRESS"
                          else ("report", calibration.mag_report(msg)))
            if entry.get(key) != value:
                entry[key] = value
                entry["changed"] = now
                self.magcal_version += 1
            entry["seen"] = now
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
            boot = getattr(msg, "time_boot_ms", None)
            if boot is not None:
                self.last_clock = now
                # When the vehicle booted, by this computer's clock. It holds still while the vehicle runs and
                # jumps forward by about its old uptime when it reboots, even if the link never dropped long
                # enough to notice (a fast reboot, a radio link). Its parameter table may then have changed.
                epoch = now - boot / 1000
                expecting = now < self.expect_reboot_until
                jump = 1.5 if expecting else 4
                # A vehicle that booted after our reboot command is the rebooted one, even if no clock was seen
                # before it (a reboot asked for right after connecting, before telemetry started).
                if (self.boot_epoch is not None and epoch - self.boot_epoch > jump
                        or expecting and self.boot_epoch is None and epoch > self.reboot_sent):
                    self.samples.clear()
                    self.on_connect(src)
                self.boot_epoch = epoch
            if kind == "RC_CHANNELS" and self.rccal is not None:
                calibration.rc_update(self.rccal, msg)
            elif kind == "GLOBAL_POSITION_INT" and (msg.lat, msg.lon) != (0, 0):
                here = (msg.lat / 1e7, msg.lon / 1e7)
                if not self.track or missions.haversine(self.track[-1][1:], here) >= 1:
                    self.track_total += 1
                    self.track.append((self.track_total, *here))
            data = msg.to_dict()
            data.pop("mavpackettype", None)
            if kind == "AUTOPILOT_VERSION":
                v = msg.flight_sw_version
                data = {"firmware": f"{v >> 24}.{(v >> 16) & 255}.{(v >> 8) & 255}",
                        "board_version": msg.board_version, "uid": msg.uid, "capabilities": msg.capabilities}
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
                   "parameters_received": len(self.indices), "parameters_expected": self.count,
                   "parameter_source": self.param_source}
            if self.reconnects:
                out["serial_reconnects"] = self.reconnects
            if raw:
                out["telemetry"] = {k: {"age_s": round(now-ts, 2), **v} for k, (ts, v) in self.samples.items()}
            else:
                out["age_s"] = {k: round(now-ts, 2) for k, (ts, _) in self.samples.items()}
            return out

    def map_state(self, after):
        """Track points newer than `after` (the page keeps the rest) and the cached mission."""
        with self.cv:
            return {"track": [[round(lat, 7), round(lon, 7)] for n, lat, lon in self.track if n > after],
                    "track_next": self.track_total, "track_reset": bool(self.track) and after < self.track[0][0] - 1,
                    "mission": self.route}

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
            for n, (name, value) in enumerate(values.items()):
                report(n, len(values), f"writing {name.upper()}")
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

    # ---------- telemetry rates ----------
    def set_rates(self, hz, messages):
        """Request stream groups at hz and single messages at their own rate; remembered across reconnects.
        messages: {MAVLINK_NAME: Hz}, 0 stops one, a negative rate returns it to the autopilot's default."""
        ids = {}
        for name, rate in messages.items():
            mid = getattr(M, "MAVLINK_MSG_ID_" + name.upper(), None)
            if mid is None:
                raise ValueError(f"未知 MAVLink 消息名 {name}，如 ATTITUDE、GLOBAL_POSITION_INT、RC_CHANNELS。")
            ids[name.upper()] = (mid, -1 if rate == 0 else 0 if rate < 0 else int(round(1e6 / rate)))
        with self.commands:
            self.require_link()
            out = {}
            if hz is not None:
                with self.cv:
                    for group in STREAMS:
                        self.link.mav.request_data_stream_send(*self.target, group, hz, 1)
                    self.stream_hz = hz
                out["stream_hz"] = hz
            acks = {}
            for name, (mid, interval) in ids.items():
                acks[name] = self.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, (mid, interval))
                if interval:
                    self.intervals[mid] = interval
                else:
                    self.intervals.pop(mid, None)
            if acks:
                out["message_acks"] = acks
        time.sleep(.6)  # let the new rates settle before counting
        probes = sorted(set(RATE_PROBES.values()) | set(ids))
        with self.listen(*probes) as inbox:
            time.sleep(3)
        counts = {}
        while not inbox.empty():
            kind = inbox.get().get_type()
            counts[kind] = counts.get(kind, 0) + 1
        out["measured_hz"] = {k: round(counts.get(k, 0) / 3, 1) for k in probes}
        return out

    # ---------- motor and servo tests ----------
    def outputs(self, msg=None):
        data = msg.to_dict() if msg else self.samples.get("SERVO_OUTPUT_RAW", (0, {}))[1]
        return {ch: data[f"servo{ch}_raw"] for ch in range(1, 17) if data.get(f"servo{ch}_raw")}

    def function_of(self, channel):
        value = self.params.get(f"SERVO{channel}_FUNCTION", (0, None))[1]
        return None if value is None else SERVO_FUNCTIONS.get(int(value), int(value))

    def watch_outputs(self, inbox, before, seconds):
        """Largest departure of each output channel from its value before the test."""
        peak, end = {}, time.monotonic() + seconds
        while (msg := self.wait(inbox, lambda m: True, end - time.monotonic())) is not None:
            for ch, pwm in self.outputs(msg).items():
                if ch in before and abs(pwm - before[ch]) > abs(peak.get(ch, before[ch]) - before[ch]):
                    peak[ch] = pwm
        with self.cv:
            return {ch: {"function": self.function_of(ch), "before": before[ch], "peak": pwm}
                    for ch, pwm in sorted(peak.items()) if abs(pwm - before[ch]) >= 20}

    def motor_test(self, motor, throttle_type, value, seconds):
        with self.commands:
            with self.cv:  # Rover arms for a motor test and disarms a moment after it ends
                self.cv.wait_for(lambda: not self.armed, timeout=4)
            self.require_disarmed("做电机测试")
            with self.cv:
                before = self.outputs()
            mark = self.event_id
            with self.listen("SERVO_OUTPUT_RAW") as inbox:
                ack = self.command(M.MAV_CMD_DO_MOTOR_TEST, (motor, throttle_type, value, seconds, 0, 0))
                moved = self.watch_outputs(inbox, before, seconds + 1) if ack == "ACCEPTED" else {}
            out = {"motor": motor, "ack": ack, "outputs_moved": moved}
            if ack != "ACCEPTED":
                time.sleep(.3)
                out["recent_messages"] = self.since(mark)
            elif not before:
                out["note"] = "没有收到 SERVO_OUTPUT_RAW，无法核对输出；请先 set_telemetry_rate 提高速率。"
            elif not moved:
                out["note"] = "飞控接受了命令但没有输出变化：该电机序号在当前车架上可能不存在（如单推船的左右差速）。"
            return out

    def servo_test(self, channel, pwm, hold):
        with self.commands:
            self.require_link()
            with self.cv:
                before = self.outputs()
                function = self.function_of(channel)
            mark = self.event_id
            with self.listen("SERVO_OUTPUT_RAW") as inbox:
                ack = self.command(M.MAV_CMD_DO_SET_SERVO, (channel, pwm))
                seen = self.wait(inbox, lambda m: abs(self.outputs(m).get(channel, 0) - pwm) <= 2, 2)                     if ack == "ACCEPTED" else None
            out = {"channel": channel, "function": function, "pwm": pwm, "ack": ack,
                   "before": before.get(channel), "confirmed": bool(seen)}
            if ack != "ACCEPTED":
                time.sleep(.3)
                out["recent_messages"] = self.since(mark)
                out["note"] = "DO_SET_SERVO 只能控制 SERVOn_FUNCTION 为 0（Disabled）或 RCIN 直通的通道；推进器和舵请用 motor_test。"
            elif hold is not None and before.get(channel):
                time.sleep(hold)
                out["restored"] = self.command(M.MAV_CMD_DO_SET_SERVO, (channel, before[channel]))
            return out

    # ---------- calibration ----------
    def free_memory(self):
        """Free heap in bytes from MEMINFO (freemem32 where the firmware sends it), or None."""
        info = self.samples.get("MEMINFO", (0, {}))[1]
        return info.get("freemem32") or (info.get("freemem") if info.get("freemem") not in (None, 65535) else None)

    def motion_dps(self):
        """How fast the board is turning (deg/s) from a recent ATTITUDE, or None."""
        ts, att = self.samples.get("ATTITUDE", (0, {}))
        if not att or time.monotonic() - ts > 3:
            return None
        rates = [att.get(k) or 0 for k in ("rollspeed", "pitchspeed", "yawspeed")]
        return math.degrees(math.sqrt(sum(r * r for r in rates)))

    def param_values(self, *prefixes):
        return {n: v[1] for n, v in self.params.items() if n.startswith(prefixes)}

    def magcal_streams(self, on):
        """Ask for calibration progress at 2 Hz while a compass calibration runs: over a telemetry radio the
        autopilot otherwise sends it rarely or not at all. Restores the previous rates afterwards."""
        ids = (M.MAVLINK_MSG_ID_MAG_CAL_PROGRESS, M.MAVLINK_MSG_ID_MAG_CAL_REPORT)
        if on:
            if self.magcal_rates is None:
                self.magcal_rates = {mid: self.intervals.get(mid) for mid in ids}
            wanted = {mid: 500000 for mid in ids}
        elif self.magcal_rates is None:
            return None
        else:
            wanted, self.magcal_rates = {mid: old or 0 for mid, old in self.magcal_rates.items()}, None
        acks = {}
        for mid, interval in wanted.items():
            if interval:
                self.intervals[mid] = interval
            else:
                self.intervals.pop(mid, None)
            try:
                acks[mid] = self.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, (mid, interval))
            except TimeoutError:
                acks[mid] = "NO_ACK"
        return acks[ids[0]]

    def compass_cal(self, action, mask, autosave, wait=0):
        if action == "status":
            return self.compass_status(wait)
        with self.commands:
            if action == "start":
                self.require_disarmed("校准罗盘")
                with self.cv:
                    self.magcal.clear()
                    self.magcal_version += 1
                mark = self.event_id
                rate_ack = self.magcal_streams(True)
                ack = self.command(M.MAV_CMD_DO_START_MAG_CAL, (mask, 0, int(autosave), 0, 0))
                time.sleep(1.5)  # a thread that could not start says so in a STATUSTEXT right after the ACK
                with self.cv:
                    texts = [e["text"] for e in self.events if e["id"] > mark]
                    params = self.param_values("COMPASS_", "SCR_")
                    free = self.free_memory()
                failure = calibration.start_failure(texts, params, free)
                slots = calibration.compass_slots(params)
                out = {"ack": ack, "started": ack == "ACCEPTED" and failure is None, "progress_stream_2hz": rate_ack,
                       "compasses": [s for s in slots if mask == 0 or mask >> s["id"] & 1]}
                if failure:
                    out["start_failed"] = failure
                    self.magcal_streams(False)
                elif ack != "ACCEPTED":
                    out["recent_messages"] = texts[-8:]
                    self.magcal_streams(False)
                else:
                    out["note"] = ("开始采样：把飞控（装在船上就把整船）缓慢绕各个轴翻转。参与校准的是 use 为 true 的罗盘；"
                                   "外置 GPS 罗盘要和飞控保持装船时的相对方向。用 action=status、wait_s=10 跟进度。"
                                   "船太大无法翻转时用 action=fixed_yaw。")
                return out
            self.require_link()
            command = {"accept": M.MAV_CMD_DO_ACCEPT_MAG_CAL, "cancel": M.MAV_CMD_DO_CANCEL_MAG_CAL}[action]
            out = {"action": action, "ack": self.command(command, (mask,))}
            self.magcal_streams(False)
            # ArduPilot flags "Compass calibrated requires reboot" once a calibration has started, even if cancelled.
            out["note"] = "重启飞控后才能解锁并使用新偏移。" if action == "accept" else                 "已取消；ArduPilot 开始过校准后会要求重启才能解锁（Compass calibrated requires reboot）。"
            return out

    def compass_status(self, wait=0):
        """Progress of every compass being calibrated. With wait, return as soon as all have a result, or after
        wait seconds with the progress so far."""
        self.require_link()

        def build():
            now = time.monotonic()
            params = self.param_values("COMPASS_")
            devices = {s["id"]: s for s in calibration.compass_slots(params)}
            compasses = {k: {**v, **({"device": devices[k]} if k in devices else {})} for k, v in self.magcal.items()}
            return calibration.mag_summary(compasses, params.get("COMPASS_OFFS_MAX"), params.get("COMPASS_CAL_FIT"),
                                           now, self.motion_dps())

        def status():
            pct = [v["progress"]["completion_pct"] for v in self.magcal.values() if v.get("progress")]
            return min(pct, default=0), 100, "compass calibration"

        with self.cv:
            if wait:
                self.wait_until(lambda: self.error or build()["state"] in ("success", "failed"), wait, status)
            out = build()
        if out["state"] in ("success", "failed") and self.magcal_rates is not None:
            with self.commands:
                self.magcal_streams(False)
        return out

    def compass_fixed_yaw(self, yaw, mask, lat, lon):
        """Large-vehicle calibration: the autopilot learns offsets from one known true heading and the
        expected field at this location (MAV_CMD_FIXED_MAG_CAL_YAW)."""
        with self.commands:
            self.require_disarmed("校准罗盘")
            names = [f"COMPASS_OFS{s}_{a}" for s in ("", "2", "3") for a in "XYZ"]
            with self.cv:
                names = [n for n in names if n in self.params]
                before = {n: self.params[n][1] for n in names}
            mark = self.event_id
            ack = self.command(M.MAV_CMD_FIXED_MAG_CAL_YAW, (yaw, mask, lat, lon), timeout=6)
            time.sleep(.5)
            after = {}
            with self.cv:
                for n in names:
                    after[n] = round(self.read(n)[0], 2)
            out = {"ack": ack, "yaw_deg": yaw, "offsets_before": {n: round(v, 2) for n, v in before.items()},
                   "offsets_after": after}
            if ack == "ACCEPTED":
                out["note"] = "已按该航向写入罗盘偏移，重启飞控后生效；之后对照 GPS 航迹或已知方位核对航向。"
            else:
                out["recent_messages"] = self.since(mark)
                out["note"] = "需要 3D GPS 定位（或给 lat/lon），且航向必须是船头真实朝向（真北，非磁北）。"
            return out

    def rc_cal(self, action):
        with self.commands:
            self.require_link()
            if action == "start":
                self.require_disarmed("校准遥控器")
                with self.cv:
                    self.rccal = {"min": {}, "max": {}, "last": {}, "chancount": None}
                ack = self.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, (M.MAVLINK_MSG_ID_RC_CHANNELS, 100000))
                return {"recording": True, "rc_channels_10hz": ack,
                        "note": "把每个摇杆、旋钮和开关推到两头各一次，然后摇杆回中、开关拨回常用位置，"
                                "再用 action=status 预览，确认后 action=apply 写入。"}
            if self.rccal is None:
                raise ValueError("遥控器校准还没开始，请先 action=start。")
            if action == "cancel":
                with self.cv:
                    self.rccal = None
                return {"recording": False, "rc_channels_rate": self.command(
                    M.MAV_CMD_SET_MESSAGE_INTERVAL, (M.MAVLINK_MSG_ID_RC_CHANNELS, self.intervals.get(M.MAVLINK_MSG_ID_RC_CHANNELS, 0)))}
            with self.cv:
                params = {n: v[1] for n, v in self.params.items() if n.startswith(("RC", "RCMAP_"))}
                return calibration.rc_proposals(self.rccal, params, self.vehicle()), self.rccal["chancount"]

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
            # A vehicle already at item seq moves straight on to the next one, so seq or later counts as resumed.
            out["resumed"] = bool(out["set_current"].get("confirmed") and out["mode_change"]["confirmed_by_heartbeat"]
                                  and (out["current_seq"] or 0) >= seq)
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

    def reboot(self, wait=0):
        """Reboot; with wait, also wait until the vehicle is back and its parameter table is complete again."""
        with self.commands:
            self.require_disarmed("重启")
            before, mark, started = self.connects, self.event_id, time.monotonic()
            ack = self.command(M.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, (1,))
            if ack == "ACCEPTED":
                with self.cv:
                    self.expect_reboot_until, self.reboot_sent = time.monotonic() + 60, started
        out = {"ack": ack}
        if ack != "ACCEPTED" or not wait:
            out["note"] = ("飞控重启后会重新上报心跳，参数表将自动重新同步"
                           + ("；USB 串口重新枚举后会自动重连。" if self.serial() else "。"))
            return out
        with self.cv:
            back = self.wait_until(lambda: self.connects > before and self.fresh(), wait,
                                   lambda: (time.monotonic() - started, wait, "waiting for the autopilot to restart"))
            complete = back and self.wait_until(self.complete, wait - (time.monotonic() - started),
                                                self.parameter_progress)
            out.update(back_online=bool(back), parameters_complete=bool(complete), parameters=len(self.indices),
                       parameter_source=self.param_source, waited_s=round(time.monotonic() - started, 1))
            out["messages"] = [e["text"] for e in self.events if e["id"] > mark][-25:]
        if not back:
            out["note"] = f"{wait} 秒内飞控没有重新上线；检查供电和连接，get_live_state 可看重连状态。"
        elif not complete:
            out["note"] = "飞控已上线，参数表还在同步；稍后用 list_parameters 的 wait_complete_s 等待。"
        return out

    def wait_parameters(self, seconds):
        with self.cv:
            return self.wait_until(self.complete, seconds, self.parameter_progress)

    def parameter_progress(self):
        return len(self.indices), self.count or None, f"loading parameters ({self.param_source})"

    def wait_until(self, predicate, timeout, status=None):
        """cv.wait_for in one-second slices, reporting progress between them. Call with self.cv held."""
        end = time.monotonic() + max(0, timeout)
        while True:
            left = end - time.monotonic()
            done = self.cv.wait_for(predicate, timeout=max(0, min(1, left)))
            if done or left <= 1:
                return done
            if status:
                report(*status())

    def generic(self, cmd, params):
        with self.commands:
            self.require_link()
            return {"command": cmd, "ack": self.command(cmd, params)}

    # ---------- missions ----------
    def mission_download(self, kind, tries=3):
        mtype = missions.TYPES[kind]
        with self.commands, self.listen("MISSION_COUNT", "MISSION_ITEM_INT", "MISSION_ITEM") as inbox:
            self.require_link()
            count = None
            for _ in range(tries):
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
            if kind == "mission":
                with self.cv:
                    self.route = [{"seq": i["seq"], "lat": i["lat"], "lon": i["lon"], "command": i["command"]}
                                  for i in items if i["seq"] > 0 and (i["lat"], i["lon"]) != (0, 0)
                                  and i["command"].startswith("NAV_") and i["command"] in missions.POSITIONAL]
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
                    if kind == "mission" and ack.type == M.MAV_MISSION_ACCEPTED:
                        with self.cv:
                            self.route = []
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
