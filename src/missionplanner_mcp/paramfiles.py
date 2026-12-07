"""Parameter files (Mission Planner .param / MAVProxy .parm) and Mission Planner parameter metadata."""
import math
import os
import re
import struct
import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

NAME = re.compile(r"[A-Z0-9_]{1,16}")
# Values that describe this particular board or its history; copying them between boards is wrong.
VOLATILE = re.compile(r"^(FORMAT_VERSION|SYSID_SW_MREV|SYS_NUM_RESETS|STAT_.*|MIS_TOTAL|CMD_TOTAL|"
                      r"FENCE_TOTAL|RALLY_TOTAL|GND_ABS_PRESS.*|GND_TEMP|LOG_LASTFILE|ARSPD_OFFSET|"
                      r"BARO\d?_GND_PRESS|.*_DEVID.*|.*_DEV_ID\d?|INS_(ACC|GYR)\d?_ID|COMPASS_PRIO\d_ID)$")
# Sensor calibration of one board, and which compass slot is used how: right when restoring the same board,
# wrong on a replacement board (its sensors, and the order it finds compasses in, differ).
CALIBRATION = re.compile(r"^(INS_ACC\d?OFFS_[XYZ]|INS_ACC\d?SCAL_[XYZ]|INS_GYR\d?OFFS_[XYZ]|INS_(ACC|GYR)\d_CALTEMP|"
                         r"INS_TCAL\d_.*|COMPASS_(OFS|DIA|ODI|MOT)\d?_[XYZ]|COMPASS_SCALE\d?|"
                         r"COMPASS_(USE|EXTERN(AL)?|ORIENT)\d?|AHRS_TRIM_[XYZ])$")
META_DIRS = [Path(os.environ.get("ProgramData", r"C:\ProgramData")) / "Mission Planner"]
# @PARAM/param.pck entry types: size, struct format, MAV_PARAM_TYPE.
PCK_TYPES = {1: (1, "b", 2), 2: (2, "h", 4), 3: (4, "i", 6), 4: (4, "f", 9)}
PCK_MAGIC, PCK_MAGIC_DEFAULTS = 0x671B, 0x671C


def float32(value):
    return struct.unpack("<f", struct.pack("<f", value))[0]


def format_value(value):
    """Shortest decimal text that survives a float32 round trip, like Mission Planner writes."""
    if not math.isfinite(value):
        raise ValueError("参数值必须是有限数。")
    if float(value).is_integer():
        return str(int(value))
    target = float32(value)
    for digits in range(1, 10):
        text = f"{target:.{digits}g}"
        if float32(float(text)) == target:
            return text
    return repr(target)


def read_param_file(path: Path):
    """Accept NAME,VALUE / NAME VALUE / NAME<TAB>VALUE lines, # comments and blank lines."""
    values, problems = {}, []
    for number, line in enumerate(path.read_text(encoding="utf-8-sig", errors="replace").splitlines(), 1):
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        parts = re.split(r"[,\s]+", line)
        if len(parts) < 2 or not NAME.fullmatch(parts[0].upper()):
            problems.append(f"第 {number} 行无法识别：{line[:60]}")
            continue
        try:
            value = float(parts[1])
        except ValueError:
            problems.append(f"第 {number} 行数值无效：{line[:60]}")
            continue
        if not math.isfinite(value):
            problems.append(f"第 {number} 行数值不是有限数：{line[:60]}")
            continue
        values[parts[0].upper()] = value
    if not values:
        raise ValueError("文件里没有可识别的参数行。")
    return values, problems


def write_param_file(path: Path, values: dict, header: str = ""):
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = [f"# {line}" for line in header.splitlines() if line]
    lines += [f"{name},{format_value(value)}" for name, value in sorted(values.items())]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def same(a, b):
    return float32(a) == float32(b)


def parse_param_pck(data: bytes):
    """ArduPilot's packed parameter file served over MAVFTP as @PARAM/param.pck: a header (magic, count, total)
    then one entry per parameter in index order. Each name shares a prefix with the previous one; zero bytes
    pad entries so they do not straddle a transfer block. Returns rows of (name, value, MAV_PARAM_TYPE)."""
    if len(data) < 6:
        raise ValueError("参数包太短。")
    magic, count, total = struct.unpack_from("<HHH", data)
    if magic not in (PCK_MAGIC, PCK_MAGIC_DEFAULTS):
        raise ValueError(f"不是 ArduPilot 参数包（magic 0x{magic:04X}）。")
    pos, last, rows = 6, b"", []
    while pos < len(data):
        if data[pos] == 0:
            pos += 1
            continue
        if pos + 2 > len(data):
            raise ValueError("参数包在条目中间结束。")
        flags, ptype = data[pos] >> 4, data[pos] & 0x0F
        if ptype not in PCK_TYPES:
            raise ValueError(f"参数包第 {len(rows) + 1} 项类型 {ptype} 无法识别。")
        size, fmt, kind = PCK_TYPES[ptype]
        name_len, common = (data[pos + 1] >> 4) + 1, data[pos + 1] & 0x0F
        name = last[:common] + data[pos + 2:pos + 2 + name_len]
        pos += 2 + name_len
        if pos + size > len(data):
            raise ValueError("参数包在数值中间结束。")
        value, = struct.unpack_from("<" + fmt, data, pos)
        pos += size * (2 if magic == PCK_MAGIC_DEFAULTS and flags & 1 else 1)  # optional default value follows
        last = name
        rows.append((name.decode("ascii"), float(value), kind))
    if len(rows) != count:
        raise ValueError(f"参数包声明 {count} 项，实际解析出 {len(rows)} 项。")
    return {"count": count, "total": total, "params": rows}


def diff(current: dict, wanted: dict, include_volatile=False, exclude_calibration=False):
    changed, missing, unchanged, skipped, calibration = [], [], 0, [], []
    for name, value in sorted(wanted.items()):
        if VOLATILE.match(name) and not include_volatile:
            skipped.append(name)
        elif exclude_calibration and CALIBRATION.match(name):
            calibration.append(name)
        elif name not in current:
            missing.append(name)
        elif same(current[name], value):
            unchanged += 1
        else:
            changed.append({"name": name, "current": current[name], "file": value})
    extra = sorted(set(current) - set(wanted))
    out = {"changed": changed, "unchanged_count": unchanged, "not_on_vehicle": missing,
           "skipped_board_specific": skipped, "only_on_vehicle_count": len(extra),
           "only_on_vehicle_sample": extra[:40]}
    if exclude_calibration:
        out["skipped_calibration"] = calibration
    return out


def metadata_file(vehicle="Rover", version=None):
    """Mission Planner caches Rover.apm.pdef.xml / ArduCopter.apm.pdef.xml plus versioned copies
    such as Rover4.7.1.apm.pdef.xml. Prefer the firmware's exact version, then the newest."""
    override = os.environ.get("MPMCP_PARAM_XML")
    if override:
        return Path(override)
    found = []
    for folder in META_DIRS:
        for path in folder.glob(f"*{vehicle}*.apm.pdef.xml"):
            ver = re.fullmatch(rf"(?:Ardu)?{vehicle}([0-9.]*)\.apm\.pdef\.xml", path.name)
            if ver:
                key = tuple(int(x) for x in ver[1].split(".") if x)
                found.append((bool(version) and key == tuple(version), key, path))
    if not found:
        return None
    return max(found)[2]


@lru_cache(maxsize=4)
def load_metadata(path: Path):
    table = {}
    for param in ET.parse(path).iter("param"):
        name = param.get("name", "").split(":")[-1]
        if not name:
            continue
        info = {"display_name": param.get("humanName"), "description": param.get("documentation")}
        for field in param.findall("field"):
            info[field.get("name", "").lower()] = (field.text or "").strip()
        values = {v.get("code"): (v.text or "").strip() for v in param.iter("value")}
        if values:
            info["values"] = values
        table[name] = {k: v for k, v in info.items() if v}
    return table


def describe(names, version=None, vehicle="Rover"):
    path = metadata_file(vehicle, version)
    if path is None or not path.is_file():
        return None, {}
    table = load_metadata(path)
    return path, {name: table.get(name) for name in names}


def check_value(meta, value):
    """Return warnings when a value falls outside the documented range or value list."""
    if not meta:
        return []
    warnings = []
    if "range" in meta:
        try:
            low, high = (float(x) for x in meta["range"].split()[:2])
            if not low <= value <= high:
                warnings.append(f"超出文档范围 {meta['range']}")
        except ValueError:
            pass
    if "values" in meta and "bitmask" not in meta:
        if format_value(value) not in meta["values"]:
            warnings.append("不在文档列出的取值中")
    return warnings
