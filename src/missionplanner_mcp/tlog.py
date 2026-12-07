"""Read telemetry logs (.tlog): what the ground station received over the link, as Mission Planner records it.

Field names are MAVLink's (GPS_RAW_INT.lat, VFR_HUD.groundspeed, SERVO_OUTPUT_RAW.servo3_raw); values are raw,
so lat/lon are in degE7 and voltages in mV, as the units say. Only messages from the vehicle's autopilot are read.
"""
import contextlib
import re
import sys
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

from pymavlink import mavutil

from .flightlog import DIALECT as M
from . import mission as missions

SERIES = re.compile(r"^([A-Z][A-Z0-9_]{1,40})\.([A-Za-z0-9_]+)$")
VEHICLES = {1: "Plane", 2: "Copter", 3: "Copter", 4: "Copter", 10: "Rover", 11: "Rover", 12: "Sub", 13: "Copter",
            14: "Copter", 15: "Copter", 16: "Plane", 19: "Plane", 20: "Plane", 21: "Plane", 22: "Plane"}


def is_tlog(path):
    return Path(path).suffix.lower() == ".tlog"


def message_class(name):
    return getattr(M, f"MAVLink_{name.lower()}_message", None)


def messages(path):
    """Yield (seconds since the epoch, message) for the vehicle's autopilot, plus link RADIO_STATUS."""
    path = Path(path)
    if not path.is_file() or path.stat().st_size < 20:
        raise ValueError("找不到 .tlog 文件或文件为空。")
    with contextlib.redirect_stdout(sys.stderr):
        log = mavutil.mavlink_connection(str(path), robust_parsing=True, notimestamps=False)
    vehicle = None
    try:
        while True:
            with contextlib.redirect_stdout(sys.stderr):
                msg = log.recv_msg()
            if msg is None:
                break
            kind = msg.get_type()
            if kind == "BAD_DATA":
                continue
            src = (msg.get_srcSystem(), msg.get_srcComponent())
            if vehicle is None:
                if kind != "HEARTBEAT" or src[1] != 1 or msg.autopilot == M.MAV_AUTOPILOT_INVALID \
                        or msg.type == M.MAV_TYPE_GCS:
                    continue
                vehicle = src
            if src == vehicle or kind == "RADIO_STATUS":
                yield msg._timestamp, msg
    finally:
        log.close()
    if vehicle is None:
        raise ValueError("tlog 里没有找到飞控心跳。")


def overview(path):
    start = end = None
    counts, fields, fix, params = Counter(), {}, Counter(), {}
    texts, modes, events, sats, speeds, track, volts, amps = [], [], [], [], [], [], [], []
    used = firmware = vehicle = None
    mode = armed = last_seq = None
    received = lost = 0
    radio = {"rssi": [], "remrssi": [], "rxerrors": 0}
    for t, msg in messages(path):
        kind = msg.get_type()
        start = t if start is None else start
        end = t if end is None else max(end, t)
        rel = round(t - start, 2)
        counts[kind] += 1
        fields.setdefault(kind, list(msg.get_fieldnames()))
        if kind == "RADIO_STATUS":
            radio["rssi"].append(msg.rssi)
            radio["remrssi"].append(msg.remrssi)
            radio["rxerrors"] = max(radio["rxerrors"], msg.rxerrors)
            continue
        seq = msg.get_seq()
        if last_seq is not None:
            lost += (seq - last_seq - 1) % 256
        last_seq, received = seq, received + 1
        if kind == "HEARTBEAT":
            vehicle = VEHICLES.get(msg.type, vehicle)
            name = mavutil.mode_string_v10(msg)
            if name != mode:
                modes.append({"t_s": rel, "mode": name})
                mode = name
            now_armed = bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
            if armed is not None and now_armed != armed:
                events.append({"t_s": rel, "event": "ARMED" if now_armed else "DISARMED"})
            armed = now_armed
        elif kind == "STATUSTEXT":
            texts.append({"t_s": rel, "severity": msg.severity, "text": msg.text})
        elif kind == "PARAM_VALUE":
            params[msg.param_id] = msg.param_value
        elif kind == "AUTOPILOT_VERSION":
            v = msg.flight_sw_version
            firmware = f"{v >> 24}.{(v >> 16) & 255}.{(v >> 8) & 255}"
        elif kind == "GPS_RAW_INT":
            fix[msg.fix_type] += 1
            if msg.satellites_visible != 255:
                sats.append(msg.satellites_visible)
            if msg.fix_type >= 3:
                if msg.vel != 65535:
                    speeds.append(msg.vel / 100)
                track.append((msg.lat / 1e7, msg.lon / 1e7))
        elif kind == "SYS_STATUS":
            if msg.voltage_battery not in (0, 65535):
                volts.append(msg.voltage_battery / 1000)
            if msg.current_battery != -1:
                amps.append(msg.current_battery / 100)
        elif kind == "BATTERY_STATUS" and msg.id == 0 and msg.current_consumed != -1:
            used = msg.current_consumed
    if start is None:
        raise ValueError("tlog 里没有飞控消息。")
    params = {**snapshot_values(path), **params}
    hops =[missions.haversine(a, b) for a, b in zip(track, track[1:])]
    link = {"packets_received": received, "packets_lost": lost,
            "loss_pct": round(100 * lost / (received + lost), 2) if received + lost else None}
    if radio["rssi"]:
        link["radio"] = {"rssi_min_max": [min(radio["rssi"]), max(radio["rssi"])],
                         "remote_rssi_min_max": [min(radio["remrssi"]), max(radio["remrssi"])],
                         "rx_errors": radio["rxerrors"]}
    return {"path": str(path), "format": "tlog", "vehicle": vehicle, "firmware": firmware,
            "size_mb": round(Path(path).stat().st_size / 2**20, 2), "duration_s": round(end - start, 1),
            "start_utc": datetime.fromtimestamp(start, timezone.utc).isoformat(timespec="seconds"),
            "mode_changes": modes[:60], "events": events[:60], "messages": texts[:80], "messages_total": len(texts),
            "parameter_records": len(params), "link": link,
            "gps": {"fix_counts": dict(fix), "satellites_min_max": [min(sats), max(sats)] if sats else None,
                    "max_speed_ms": round(max(speeds), 2) if speeds else None,
                    "distance_m": round(sum(h for h in hops if h < 50), 1),
                    "bbox": [min(p[0] for p in track), min(p[1] for p in track),
                             max(p[0] for p in track), max(p[1] for p in track)] if track else None},
            "battery": {"voltage_min_max": [round(min(volts), 2), round(max(volts), 2)] if volts else None,
                        "current_max_a": round(max(amps), 2) if amps else None, "consumed_mah": used},
            "message_types": {k: {"count": c, "fields": fields[k]} for k, c in sorted(counts.items())},
            "note": "tlog 是数传收到的遥测（通常 2–10 Hz），细节不如飞控 .BIN；字段为 MAVLink 原始值，单位见 log_series。"}


def series(path, names, start_s=None, end_s=None):
    wanted = {}
    for name in names:
        match = SERIES.match(name)
        cls = message_class(match[1]) if match else None
        if cls is None:
            raise ValueError(f"tlog 字段写法为 MAVLink消息.字段，如 GPS_RAW_INT.lat、VFR_HUD.groundspeed，收到 {name}")
        if match[2] not in cls.fieldnames:
            raise ValueError(f"{match[1]} 没有字段 {match[2]}，可用：{', '.join(cls.fieldnames)}")
        wanted.setdefault(match[1], []).append(match[2])
    data = {f"{m}.{f}": [] for m, fs in wanted.items() for f in fs}
    start, seen = None, set()
    for t, msg in messages(path):
        start = t if start is None else start
        kind = msg.get_type()
        if kind not in wanted:
            continue
        seen.add(kind)
        rel = t - start
        if (start_s is not None and rel < start_s) or (end_s is not None and rel > end_s):
            continue
        for f in wanted[kind]:
            value = getattr(msg, f)
            if isinstance(value, (int, float)):
                data[f"{kind}.{f}"].append((rel, float(value)))
    missing = set(wanted) - seen
    if missing:
        raise ValueError(f"tlog 里没有 {', '.join(sorted(missing))} 消息；用 log_overview 查看 message_types。")
    units = {f"{m}.{f}": {"units": message_class(m).fieldunits_by_name.get(f), "description": None}
             for m, fs in wanted.items() for f in fs}
    return data, units


def snapshots(path):
    """Parameter tables the live session read over MAVFTP while recording this tlog (they never pass through
    it as PARAM_VALUE), oldest first."""
    path = Path(path)
    return sorted(path.parent.glob(f"{path.stem}-params-*.param"))


def snapshot_values(path, search=""):
    from .paramfiles import read_param_file
    values = {}
    for snap in snapshots(path):
        try:
            values.update({k: v for k, v in read_param_file(snap)[0].items() if search.upper() in k})
        except (OSError, ValueError):
            continue
    return values


def parameters(path, search=""):
    values = snapshot_values(path, search)
    for _, msg in messages(path):
        if msg.get_type() == "PARAM_VALUE" and search.upper() in msg.param_id:
            values[msg.param_id] = msg.param_value
    return values


def track(path):
    """(lon, lat, speed) points, mission waypoints (seq, lon, lat) and mode changes (lon, lat, name)."""
    points, waypoints, modes, mode = [], {}, [], None
    for _, msg in messages(path):
        kind = msg.get_type()
        if kind == "GPS_RAW_INT" and msg.fix_type >= 3:
            points.append((msg.lon / 1e7, msg.lat / 1e7, 0 if msg.vel == 65535 else msg.vel / 100))
        elif kind == "MISSION_ITEM_INT" and getattr(msg, "mission_type", 0) == 0 and (msg.x, msg.y) != (0, 0):
            waypoints[msg.seq] = (msg.seq, msg.y / 1e7, msg.x / 1e7)
        elif kind == "HEARTBEAT":
            name = mavutil.mode_string_v10(msg)
            if name != mode and points:
                modes.append((points[-1][0], points[-1][1], name))
            mode = name
    return points, [waypoints[k] for k in sorted(waypoints)], modes
