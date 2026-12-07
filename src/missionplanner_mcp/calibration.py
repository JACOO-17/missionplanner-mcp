"""Compass and RC calibration bookkeeping, kept apart from the link so it can be tested on its own."""
import math

from .flightlog import DIALECT as M

MAG_STATUS = {v: e.name.removeprefix("MAG_CAL_") for v, e in M.enums["MAG_CAL_STATUS"].items()}
MOVED_US = 300   # a channel whose stick or switch moved less than this is left alone


def mag_progress(msg):
    return {"status": MAG_STATUS.get(msg.cal_status, msg.cal_status), "completion_pct": msg.completion_pct,
            "attempt": msg.attempt}


def mag_report(msg):
    return {"status": MAG_STATUS.get(msg.cal_status, msg.cal_status), "autosaved": bool(msg.autosaved),
            "fitness": round(msg.fitness, 2), "offsets": [round(v, 1) for v in (msg.ofs_x, msg.ofs_y, msg.ofs_z)],
            "offset_length": round(math.hypot(msg.ofs_x, msg.ofs_y, msg.ofs_z), 1),
            "diagonals": [round(v, 3) for v in (msg.diag_x, msg.diag_y, msg.diag_z)],
            "scale_factor": round(getattr(msg, "scale_factor", 0) or 0, 3)}


def mag_summary(compasses, offsets_max=None):
    """compasses: {id: {"progress": ..., "report": ...}} -> overall state and advice."""
    out = {"compasses": {str(k): v for k, v in sorted(compasses.items())}}
    reports = [v["report"] for v in compasses.values() if "report" in v]
    if not compasses:
        out["state"] = "waiting"
        out["advice"] = "还没收到校准进度。确认已 start，且飞控开始转动采样（进度消息约 1 Hz）。"
    elif reports and len(reports) == len(compasses):
        ok = all(r["status"] == "SUCCESS" for r in reports)
        out["state"] = "success" if ok else "failed"
        advice = []
        if ok and not all(r["autosaved"] for r in reports):
            advice.append("校准成功但未自动保存，调用 action=accept 保存。")
        if ok:
            advice.append("保存后需要重启飞控才会使用新偏移（reboot_autopilot）。")
        else:
            advice.append("校准失败：远离金属和电机电源线重试；若一直 FAILED_RADIUS/FAILED_ORIENTATION，检查罗盘安装方向和干扰。")
        if offsets_max and any(r["offset_length"] > offsets_max for r in reports):
            advice.append(f"有罗盘偏移超过 COMPASS_OFFS_MAX={offsets_max:g}，附近可能有强磁干扰。")
        out["advice"] = " ".join(advice)
    else:
        pct = [v["progress"]["completion_pct"] for v in compasses.values() if "progress" in v]
        out["state"] = "running"
        out["advice"] = (f"进度 {min(pct) if pct else 0}%：继续把飞控（或整船）缓慢绕各个轴翻转，"
                         "让每个方向都朝下一次，直到所有罗盘 100%。")
    return out


def rc_update(cal, msg):
    """Track the range each RC input channel has covered since calibration started."""
    count = min(msg.chancount, 18) if msg.chancount else 18
    for ch in range(1, count + 1):
        pwm = getattr(msg, f"chan{ch}_raw", 0)
        if not pwm or pwm == 65535:
            continue
        cal["last"][ch] = pwm
        cal["min"][ch] = min(cal["min"].get(ch, pwm), pwm)
        cal["max"][ch] = max(cal["max"].get(ch, pwm), pwm)
    cal["chancount"] = msg.chancount


def rc_proposals(cal, params, vehicle):
    """Proposed RCn_MIN/MAX/TRIM for channels that moved. Trim is where the stick rests now;
    a Copter/Plane throttle (RCMAP_THROTTLE) rests at the bottom, so its trim is its minimum."""
    throttle = int(params.get("RCMAP_THROTTLE", 3)) if vehicle in ("Copter", "Plane", "Heli") else None
    rows, values = [], {}
    for ch in sorted(cal["min"]):
        low, high, rest = cal["min"][ch], cal["max"][ch], cal["last"][ch]
        moved = high - low >= MOVED_US
        trim = low if ch == throttle else min(max(rest, low), high)
        row = {"channel": ch, "min": low, "max": high, "trim": trim, "moved": moved,
               "current": {k: params.get(f"RC{ch}_{k.upper()}") for k in ("min", "max", "trim")}}
        if moved:
            if not 800 <= low <= trim <= high <= 2200:
                row["skipped"] = "范围不合理（应在 800–2200 µs），请重新拨动该通道。"
            else:
                values.update({f"RC{ch}_MIN": low, f"RC{ch}_MAX": high, f"RC{ch}_TRIM": trim})
        rows.append(row)
    return rows, values
