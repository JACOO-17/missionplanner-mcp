"""Read DataFlash .BIN logs the way Mission Planner's log browser does: overview, series, parameters, plots."""
import contextlib
import math
import os
import re
import sys
import xml.etree.ElementTree as ET
from collections import Counter
from datetime import datetime, timezone
from functools import lru_cache
from pathlib import Path

from pymavlink import DFReader, mavutil

from . import mission as missions
from . import tlog

MP_DATA = Path(os.environ.get("ProgramData", r"C:\ProgramData")) / "Mission Planner"
# Vehicle -> (flight mode names, Mission Planner log field documentation file)
VEHICLES = {"Rover": (mavutil.mode_mapping_rover, "LogMessagesRover.xml"),
            "Copter": (mavutil.mode_mapping_acm, "LogMessagesCopter.xml"),
            "Plane": (mavutil.mode_mapping_apm, "LogMessagesPlane.xml"),
            "Sub": (mavutil.mode_mapping_sub, "LogMessagesCopter.xml"),
            "Tracker": (mavutil.mode_mapping_tracker, "LogMessagesTracker.xml")}
SERIES = re.compile(r"^([A-Z0-9]{2,4})(?:\[(\d+)\])?\.([A-Za-z0-9_]+)$")
ERROR_SUBSYSTEMS = {2: "RADIO", 3: "COMPASS", 5: "FAILSAFE_RADIO", 6: "FAILSAFE_BATT", 8: "FAILSAFE_GCS",
                    9: "FAILSAFE_FENCE", 10: "FLIGHT_MODE", 11: "GPS", 12: "CRASH_CHECK", 16: "EKFCHECK",
                    17: "FAILSAFE_EKFINAV", 18: "BARO", 19: "CPU", 24: "THRUST_LOSS", 26: "TERRAIN"}
EVENTS = {10: "ARMED", 11: "DISARMED", 15: "AUTO_ARMED", 18: "LAND_COMPLETE", 28: "NOT_LANDED",
          57: "FENCE_FLOOR_ENABLE", 63: "SURFACED", 64: "NOT_SURFACED"}


def open_log(path):
    path = Path(path)
    if not path.is_absolute():
        raise ValueError("请输入日志文件的绝对路径。")
    if not path.is_file() or path.suffix.lower() != ".bin":
        raise ValueError("请选择本地 .BIN 日志文件（.tlog 支持 log_overview、log_series、log_parameters、plot_log、"
                         "plot_log_track；自动诊断需要 .BIN 的高频数据）。")
    with path.open("rb") as handle:
        if handle.read(2) != b"\xa3\x95":
            raise ValueError("缺少 DataFlash 文件头。")
    # DFReader prints progress to stdout, which stdio MCP reserves for protocol frames.
    with contextlib.redirect_stdout(sys.stderr):
        return DFReader.DFReader_binary(str(path), zero_time_base=False)


@contextlib.contextmanager
def reading(path):
    log = open_log(path)
    try:
        with contextlib.redirect_stdout(sys.stderr):
            yield log
    finally:
        log.close()


def time_us(msg):
    return getattr(msg, "TimeUS", None)


def vehicle_of(log):
    """Firmware banner in the first MSG records, e.g. 'ArduRover V4.7.1' or 'ArduCopter V4.6.3'."""
    log.rewind()
    for _ in range(30):
        msg = log.recv_match(type="MSG")
        if msg is None:
            break
        found = re.search(r"Ardu(Rover|Copter|Plane|Sub)|Antenna(Tracker)|^(Rover|Copter|Plane|Sub|Blimp)\b", msg.Message)
        if found:
            return next(g for g in found.groups() if g)
    return "Rover"


def mode_name(vehicle, number):
    return VEHICLES.get(vehicle, VEHICLES["Rover"])[0].get(number, number)


@lru_cache(maxsize=4)
def field_docs(vehicle="Rover"):
    path = MP_DATA / VEHICLES.get(vehicle, VEHICLES["Rover"])[1]
    if not path.is_file():
        return {}
    docs = {}
    for fmt in ET.parse(path).iter("logformat"):
        fields = {f.get("name"): {"units": f.get("units"), "description": (f.findtext("description") or "").strip()}
                  for f in fmt.iter("field")}
        docs[fmt.get("name")] = {"description": (fmt.findtext("description") or "").strip(), "fields": fields}
    return docs


def types_present(log):
    return {log.id_to_name[i]: c for i, c in enumerate(log.counts) if c and i in log.id_to_name}


def first_time(log):
    log.rewind()
    while (msg := log.recv_msg()) is not None:
        if time_us(msg):
            return msg.TimeUS
    return 0


def overview(path):
    if tlog.is_tlog(path):
        return tlog.overview(path)
    with reading(path) as log:
        counts = types_present(log)
        vehicle = vehicle_of(log)
        start = first_time(log)
        end = start
        messages, modes, errors, events = [], [], [], []
        params = 0
        gps_fix, sats, speeds, track = Counter(), [], [], []
        volts, amps, used = [], [], None
        utc_start = None
        log.rewind()
        wanted = ["MSG", "MODE", "ERR", "EV", "PARM", "GPS", "BAT", "ARM", "VER"]
        while (msg := log.recv_match(type=wanted)) is not None:
            kind = msg.get_type()
            t = time_us(msg)
            rel = round((t - start) / 1e6, 2) if t else None
            if kind == "MSG":
                messages.append({"t_s": rel, "text": msg.Message.rstrip("\0")})
            elif kind == "MODE":
                modes.append({"t_s": rel, "mode": mode_name(vehicle, msg.Mode), "mode_num": getattr(msg, "ModeNum", None),
                              "reason": getattr(msg, "Rsn", None)})
            elif kind == "ERR":
                errors.append({"t_s": rel, "subsystem": ERROR_SUBSYSTEMS.get(msg.Subsys, msg.Subsys), "code": msg.ECode})
            elif kind == "EV":
                events.append({"t_s": rel, "event": EVENTS.get(msg.Id, msg.Id)})
            elif kind == "ARM":
                events.append({"t_s": rel, "event": "ARMED" if msg.ArmState else "DISARMED",
                               "method": getattr(msg, "Method", None)})
            elif kind == "PARM":
                params += 1
            elif kind == "GPS" and getattr(msg, "I", 0) == 0:
                gps_fix[int(msg.Status)] += 1
                sats.append(int(msg.NSats))
                if msg.Status >= 3:
                    speeds.append(msg.Spd)
                    track.append((msg.Lat, msg.Lng))
                    if utc_start is None and getattr(msg, "GWk", 0):
                        unix = 315964800 + msg.GWk * 604800 + msg.GMS / 1000 - 18 - (t - start) / 1e6
                        utc_start = datetime.fromtimestamp(unix, timezone.utc).isoformat(timespec="seconds")
            elif kind == "BAT" and getattr(msg, "Inst", getattr(msg, "Instance", 0)) == 0:
                volts.append(msg.Volt)
                amps.append(msg.Curr)
                used = getattr(msg, "CurrTot", used)
            if t:
                end = max(end, t)
        distance = sum(missions.haversine(a, b) for a, b in zip(track, track[1:]) if missions.haversine(a, b) < 50)
        unique, seen = [], set()
        for e in events:  # ARM and EV both record the same arming change
            if (e["t_s"], e["event"]) not in seen:
                seen.add((e["t_s"], e["event"]))
                unique.append(e)
        events = unique
        arming = [e for e in events if e["event"] in ("ARMED", "DISARMED")]
        if arming and arming[0]["event"] == "DISARMED":
            # With LOG_DISARMED=0 the file only opens once the vehicle is armed.
            events.insert(0, {"t_s": 0.0, "event": "ARMED_AT_LOG_START"})
        result = {"path": str(path), "vehicle": vehicle, "size_mb": round(Path(path).stat().st_size / 2**20, 2),
                  "duration_s": round((end - start) / 1e6, 1), "start_utc": utc_start,
                  "first_messages": [m["text"] for m in messages[:8]],
                  "mode_changes": modes[:60], "events": events[:60], "errors": errors[:60],
                  "messages": messages[:80], "messages_total": len(messages), "parameter_records": params,
                  "gps": {"fix_counts": dict(gps_fix), "satellites_min_max": [min(sats), max(sats)] if sats else None,
                          "max_speed_ms": round(max(speeds), 2) if speeds else None,
                          "distance_m": round(distance, 1),
                          "bbox": [min(p[0] for p in track), min(p[1] for p in track),
                                   max(p[0] for p in track), max(p[1] for p in track)] if track else None},
                  "battery": {"voltage_min_max": [round(min(volts), 2), round(max(volts), 2)] if volts else None,
                              "current_max_a": round(max(amps), 2) if amps else None,
                              "consumed_mah": round(used, 1) if used is not None else None},
                  "message_types": {name: {"count": count, "fields": [c for c in log.formats[log.name_to_id[name]].columns
                                                                      if c != "TimeUS"]}
                                    for name, count in sorted(counts.items()) if name not in {"FMT", "FMTU", "UNIT", "MULT"}}}
        return result


def series(path, names, start_s=None, end_s=None, max_points=200):
    """names like GPS.Spd, BAT.Volt, RCOU.C3, XKF1[0].Roll (instance in brackets); for a .tlog, GPS_RAW_INT.lat."""
    if tlog.is_tlog(path):
        data, docs = tlog.series(path, names, start_s, end_s)
        return condense(data, docs, max_points), data
    wanted = {}
    for name in names:
        match = SERIES.match(name)
        if not match:
            raise ValueError(f"字段写法应为 消息.字段，例如 GPS.Spd 或 XKF1[0].Roll，收到 {name}")
        msg, inst, field = match[1], match[2], match[3]
        wanted.setdefault((msg, None if inst is None else int(inst)), []).append(field)
    with reading(path) as log:
        present = types_present(log)
        docs = field_docs(vehicle_of(log))
        for (msg, _), fields in wanted.items():
            if msg not in present:
                raise ValueError(f"日志里没有 {msg} 消息。可用：{', '.join(sorted(present))}")
            columns = log.formats[log.name_to_id[msg]].columns
            for field in fields:
                if field not in columns:
                    raise ValueError(f"{msg} 没有字段 {field}，可用：{', '.join(columns)}")
        start = first_time(log)
        data = {f"{m}{'' if i is None else f'[{i}]'}.{f}": [] for (m, i), fs in wanted.items() for f in fs}
        log.rewind()
        while (msg := log.recv_match(type=sorted({m for m, _ in wanted}))) is not None:
            t = time_us(msg)
            if t is None:
                continue
            rel = (t - start) / 1e6
            if (start_s is not None and rel < start_s) or (end_s is not None and rel > end_s):
                continue
            kind = msg.get_type()
            inst = next((getattr(msg, a) for a in ("I", "C", "Instance", "Inst") if hasattr(msg, a)), None)
            for (m, i), fields in wanted.items():
                if m != kind or (i is not None and inst != i):
                    continue
                for f in fields:
                    value = getattr(msg, f)
                    if isinstance(value, (int, float)) and math.isfinite(value):
                        data[f"{m}{'' if i is None else f'[{i}]'}.{f}"].append((rel, float(value)))
    docs = {key: docs.get(key.split("[")[0].split(".")[0], {}).get("fields", {}).get(key.split(".")[-1], {})
            for key in data}
    return condense(data, docs, max_points), data


def condense(data, docs, max_points):
    """Per-field statistics plus at most max_points evenly spaced samples."""
    out = {}
    for key, points in data.items():
        doc = docs.get(key) or {}
        values = [v for _, v in points]
        stride = max(1, math.ceil(len(points) / max_points))
        out[key] = {"units": doc.get("units"), "description": doc.get("description"), "count": len(points),
                    "min": min(values) if values else None, "max": max(values) if values else None,
                    "mean": round(sum(values) / len(values), 4) if values else None,
                    "first": values[0] if values else None, "last": values[-1] if values else None,
                    "points": [[round(t, 2), round(v, 5)] for t, v in points[::stride]]}
    return out


def parameters(path, search=""):
    if tlog.is_tlog(path):
        return tlog.parameters(path, search)
    values = {}
    with reading(path) as log:
        while (msg := log.recv_match(type="PARM")) is not None:
            if search.upper() in msg.Name:
                values[msg.Name] = msg.Value
    return values


def plot(path, names, out_path: Path, start_s=None, end_s=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    summary, data = series(path, names, start_s, end_s, max_points=50)
    units = {}
    for key, info in summary.items():
        units.setdefault(info["units"] or "", []).append(key)
    fig, axes = plt.subplots(len(units), 1, figsize=(11, 2.6 * len(units) + 0.6), sharex=True, squeeze=False)
    for ax, (unit, keys) in zip(axes[:, 0], units.items()):
        for key in keys:
            points = data[key]
            ax.plot([p[0] for p in points], [p[1] for p in points], linewidth=1, label=key)
        ax.set_ylabel(unit or "value")
        ax.grid(alpha=.3)
        ax.legend(loc="upper right", fontsize=8)
    axes[-1, 0].set_xlabel("time since log start (s)")
    fig.suptitle(Path(path).name, fontsize=10)
    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=110)
    plt.close(fig)
    return {k: {x: v for x, v in info.items() if x != "points"} for k, info in summary.items()}


def bin_track(path):
    points, waypoints, modes = [], [], []
    with reading(path) as log:
        vehicle = vehicle_of(log)
        log.rewind()
        while (msg := log.recv_match(type=["GPS", "CMD", "MODE"])) is not None:
            kind = msg.get_type()
            if kind == "GPS" and getattr(msg, "I", 0) == 0 and msg.Status >= 3:
                points.append((msg.Lng, msg.Lat, msg.Spd))
            elif kind == "CMD" and (msg.Lat, msg.Lng) != (0, 0):
                waypoints.append((msg.CNum, msg.Lng, msg.Lat))
            elif kind == "MODE" and points:
                modes.append((points[-1][0], points[-1][1], mode_name(vehicle, msg.Mode)))
    return points, waypoints, modes


def plot_track(path, out_path: Path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    points, waypoints, modes = tlog.track(path) if tlog.is_tlog(path) else bin_track(path)
    if not points:
        raise ValueError("日志里没有 3D 定位的 GPS 记录，无法画航迹。")
    fig, ax = plt.subplots(figsize=(9, 8))
    scatter = ax.scatter([p[0] for p in points], [p[1] for p in points], c=[p[2] for p in points],
                         s=4, cmap="viridis")
    fig.colorbar(scatter, ax=ax, label="GPS speed (m/s)")
    ax.plot(points[0][0], points[0][1], "g^", markersize=10, label="start")
    ax.plot(points[-1][0], points[-1][1], "rs", markersize=9, label="end")
    if waypoints:
        ax.plot([w[1] for w in waypoints], [w[2] for w in waypoints], "r--", linewidth=.8, marker="o", label="mission")
        for num, lng, lat in waypoints:
            ax.annotate(str(num), (lng, lat), xytext=(4, 4), textcoords="offset points", fontsize=8, color="red")
    # Mode changes often happen at the same spot (e.g. at the dock); stack their labels instead of overprinting.
    placed = []
    near = 0.04 * max(max(p[0] for p in points) - min(p[0] for p in points),
                      max(p[1] for p in points) - min(p[1] for p in points), 1e-6)
    for lng, lat, mode in modes:
        stack = sum(1 for p in placed if abs(p[0] - lng) < near and abs(p[1] - lat) < near)
        placed.append((lng, lat))
        ax.annotate(str(mode), (lng, lat), xytext=(8, -12 - 10 * stack), textcoords="offset points",
                    fontsize=7, color="purple")
    mean_lat = sum(p[1] for p in points) / len(points)
    ax.set_aspect(1 / math.cos(math.radians(mean_lat)))
    ax.set_xlabel("longitude")
    ax.set_ylabel("latitude")
    ax.ticklabel_format(useOffset=False)
    ax.grid(alpha=.3)
    ax.legend(loc="best", fontsize=8)
    ax.set_title(Path(path).name)
    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=110)
    plt.close(fig)
    distance = sum(missions.haversine((a[1], a[0]), (b[1], b[0])) for a, b in zip(points, points[1:]))
    return {"gps_points": len(points), "mission_points": len(waypoints), "distance_m": round(distance, 1),
            "max_speed_ms": round(max(p[2] for p in points), 2)}
