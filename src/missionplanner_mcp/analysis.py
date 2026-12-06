"""Summarize recorded measurements; do not infer live vehicle state."""
import math
from collections import Counter
from pathlib import Path
from pymavlink import DFReader, mavutil


def summarize(path: Path):
    if not path.is_file() or path.suffix.lower() not in {".bin", ".tlog"}:
        raise ValueError("请选择本地 .BIN 或 .tlog 文件。")
    onboard = path.suffix.lower() == ".bin"
    if onboard:
        with path.open("rb") as handle:
            if handle.read(2) != b"\xa3\x95":
                raise ValueError("缺少 DataFlash 文件头。")
    log = DFReader.DFReader_binary(str(path)) if onboard else mavutil.mavlogfile(str(path))
    fixes = Counter()
    events = Counter()
    settings = {}
    reports = []
    satellites = []
    total = 0
    names = {"COMPASS_OFS_X", "COMPASS_OFS_Y", "COMPASS_OFS_Z", "COMPASS_OFFS_MAX"}
    try:
        while (msg := log.recv_msg()) is not None:
            kind = msg.get_type()
            if kind == "BAD_DATA" or (not onboard and msg.get_srcComponent() != 1):
                continue
            total += 1
            if kind in {"GPS", "GPS_RAW_INT"}:
                if kind == "GPS" and getattr(msg, "I", 0) != 0:
                    continue
                fix, sats = (msg.Status, msg.NSats) if onboard else (msg.fix_type, msg.satellites_visible)
                fixes[int(fix)] += 1
                if sats != 255:
                    satellites.append(int(sats))
            elif kind in {"PARAM_VALUE", "PARM"}:
                name, val = (msg.Name, msg.Value) if onboard else (msg.param_id, msg.param_value)
                if name in names and math.isfinite(val):
                    settings[name] = val
            elif kind in {"STATUSTEXT", "MSG"}:
                s = (msg.Message if onboard else msg.text).rstrip("\0")
                if any(term in s.lower() for term in ("compass", "mag anomaly", "prearm", "calibrat")):
                    events[s] += 1
            elif kind == "MAG_CAL_REPORT":
                norm = math.hypot(msg.ofs_x, msg.ofs_y, msg.ofs_z)
                if math.isfinite(norm):
                    reports.append({"compass_id": msg.compass_id, "status": msg.cal_status,
                                    "offset_mg": round(norm, 1)})
    finally:
        log.close()
    if not total:
        raise ValueError("没有找到可解析的飞控记录。")
    result = {"path": str(path), "messages": total, "gps_fix_counts": dict(fixes),
              "satellites_min_max": [min(satellites), max(satellites)] if satellites else None,
              "compass_parameters_last_seen": settings, "last_cal_reports": reports[-8:],
              "messages_of_interest": events.most_common(20)}
    axes = [settings.get("COMPASS_OFS_" + axis) for axis in "XYZ"]
    if all(v is not None for v in axes):
        norm = math.hypot(*axes)
        result["compass1_offset_mg"] = round(norm, 1)
        if "COMPASS_OFFS_MAX" in settings:
            result["above_recorded_limit"] = norm > settings["COMPASS_OFFS_MAX"]
    return result

