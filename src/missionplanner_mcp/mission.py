"""Mission items: friendly dicts <-> MAVLink fields, and Mission Planner .waypoints (QGC WPL 110) files."""
import math
from pathlib import Path

from .flightlog import DIALECT

TYPES = {"mission": 0, "fence": 1, "rally": 2}
FRAMES = {"GLOBAL": 0, "MISSION": 2, "GLOBAL_RELATIVE_ALT": 3, "GLOBAL_TERRAIN_ALT": 10,
          "GLOBAL_INT": 5, "GLOBAL_RELATIVE_ALT_INT": 6}
COMMANDS = {name[len("MAV_CMD_"):]: value for value, entry in DIALECT.enums["MAV_CMD"].items()
            if (name := entry.name).startswith("MAV_CMD_") and name != "MAV_CMD_ENUM_END"}
COMMAND_NAMES = {value: name for name, value in COMMANDS.items()}
# Commands whose x/y are a position. Others put plain numbers in x/y/z.
POSITIONAL = {"NAV_WAYPOINT", "NAV_LOITER_UNLIM", "NAV_LOITER_TURNS", "NAV_LOITER_TIME", "NAV_LAND",
              "NAV_TAKEOFF", "NAV_SPLINE_WAYPOINT", "NAV_LOITER_TO_ALT", "NAV_RETURN_TO_LAUNCH",
              "DO_SET_HOME", "DO_SET_ROI", "DO_SET_ROI_LOCATION", "NAV_FENCE_RETURN_POINT",
              "NAV_FENCE_POLYGON_VERTEX_INCLUSION", "NAV_FENCE_POLYGON_VERTEX_EXCLUSION",
              "NAV_FENCE_CIRCLE_INCLUSION", "NAV_FENCE_CIRCLE_EXCLUSION", "NAV_RALLY_POINT", "DO_LAND_START"}


def command_id(command):
    if isinstance(command, int) or (isinstance(command, str) and command.isdigit()):
        return int(command)
    key = str(command).upper().removeprefix("MAV_CMD_")
    for candidate in (key, "NAV_" + key, "DO_" + key, "CONDITION_" + key):
        if candidate in COMMANDS:
            return COMMANDS[candidate]
    raise ValueError(f"未知的航点命令 {command}，例如 WAYPOINT、LOITER_TIME、DO_CHANGE_SPEED、RETURN_TO_LAUNCH。")


def frame_id(frame):
    if isinstance(frame, int) or (isinstance(frame, str) and frame.isdigit()):
        return int(frame)
    key = str(frame).upper().removeprefix("MAV_FRAME_")
    if key not in FRAMES:
        raise ValueError(f"未知坐标系 {frame}，可用 {', '.join(FRAMES)}")
    return FRAMES[key]


def normalize(item, seq):
    """Friendly dict -> canonical item. lat/lon in degrees, alt in metres."""
    cmd = command_id(item.get("command", "WAYPOINT"))
    name = COMMAND_NAMES.get(cmd, str(cmd))
    lat, lon = item.get("lat", 0) or 0, item.get("lon", 0) or 0
    x, y = (item.get("x"), item.get("y"))
    if x is None and y is None:
        x, y = lat, lon
    if name in POSITIONAL and (x, y) != (0, 0):
        if not (-90 <= x <= 90 and -180 <= y <= 180):
            raise ValueError(f"第 {seq} 项经纬度超出范围：{x}, {y}")
    frame = frame_id(item.get("frame", "GLOBAL_RELATIVE_ALT" if name in POSITIONAL else "MISSION"))
    values = [float(item.get(f"param{i}", 0) or 0) for i in range(1, 5)]
    z = float(item.get("alt", item.get("z", 0)) or 0)
    for v in (*values, x, y, z):
        if not math.isfinite(float(v)):
            raise ValueError(f"第 {seq} 项包含非有限数值。")
    return {"seq": seq, "command": name, "command_id": cmd, "frame": frame,
            "param1": values[0], "param2": values[1], "param3": values[2], "param4": values[3],
            "lat": float(x), "lon": float(y), "alt": z, "autocontinue": int(bool(item.get("autocontinue", 1)))}


def wire(item):
    """Canonical item -> (x, y) for MISSION_ITEM_INT. Positions in 1e7 degrees."""
    if item["frame"] in (0, 3, 5, 6, 10) or item["command"] in POSITIONAL:
        return int(round(item["lat"] * 1e7)), int(round(item["lon"] * 1e7))
    return int(item["lat"]), int(item["lon"])


def from_message(msg):
    cmd = msg.command
    name = COMMAND_NAMES.get(cmd, str(cmd))
    positional = msg.frame in (0, 3, 5, 6, 10) or name in POSITIONAL
    scale = 1e-7 if msg.get_type() == "MISSION_ITEM_INT" and positional else 1
    clean = lambda v: round(v, 6) if math.isfinite(v) else None
    return {"seq": msg.seq, "command": name, "command_id": cmd, "frame": msg.frame,
            "param1": clean(msg.param1), "param2": clean(msg.param2), "param3": clean(msg.param3),
            "param4": clean(msg.param4), "lat": round(msg.x * scale, 7), "lon": round(msg.y * scale, 7),
            "alt": clean(msg.z), "autocontinue": msg.autocontinue}


def haversine(a, b):
    r = 6371008.8
    p1, p2 = math.radians(a[0]), math.radians(b[0])
    dp, dl = p2 - p1, math.radians(b[1] - a[1])
    h = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(h))


def route_length(items, start=None):
    points = [(i["lat"], i["lon"]) for i in items
              if i["command"] in {"NAV_WAYPOINT", "NAV_SPLINE_WAYPOINT", "NAV_LOITER_TIME",
                                  "NAV_LOITER_UNLIM", "NAV_LOITER_TURNS"} and (i["lat"], i["lon"]) != (0, 0)]
    if start and tuple(start) != (0, 0):  # Home is 0,0 until the vehicle has its first fix
        points.insert(0, tuple(start))
    legs = [round(haversine(a, b), 1) for a, b in zip(points, points[1:])]
    return {"total_m": round(sum(legs), 1), "legs_m": legs}


def write_waypoints(path: Path, items):
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = ["QGC WPL 110"]
    for i in items:
        lines.append("\t".join(str(v) for v in (
            i["seq"], int(i["seq"] == 0), i["frame"], i["command_id"],
            f"{i['param1']:.8f}", f"{i['param2']:.8f}", f"{i['param3']:.8f}", f"{i['param4']:.8f}",
            f"{i['lat']:.8f}", f"{i['lon']:.8f}", f"{i['alt']:.6f}", i["autocontinue"])))
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def read_waypoints(path: Path):
    lines = [l for l in path.read_text(encoding="utf-8-sig").splitlines() if l.strip()]
    if not lines or not lines[0].startswith("QGC WPL"):
        raise ValueError("不是 Mission Planner 航点文件（首行应为 QGC WPL 110）。")
    items = []
    for number, line in enumerate(lines[1:], 2):
        cols = line.split()
        if len(cols) != 12:
            raise ValueError(f"第 {number} 行应有 12 列，实际 {len(cols)} 列。")
        seq, _, frame, cmd = (int(c) for c in cols[:4])
        p = [float(c) for c in cols[4:11]]
        items.append(normalize({"command": cmd, "frame": frame, "param1": p[0], "param2": p[1],
                                "param3": p[2], "param4": p[3], "x": p[4], "y": p[5], "alt": p[6],
                                "autocontinue": int(cols[11])}, seq))
    return items
