"""Compass and RC calibration bookkeeping, kept apart from the link so it can be tested on its own."""
import math

from .flightlog import DIALECT as M

MAG_STATUS = {v: e.name.removeprefix("MAG_CAL_") for v, e in M.enums["MAG_CAL_STATUS"].items()}
MOVED_US = 300   # a channel whose stick or switch moved less than this is left alone
# AP_Compass_Backend::DevTypes and AP_HAL::Device::BusType, to name the sensor behind COMPASS_DEV_IDn.
COMPASS_TYPES = {0x01: "HMC5883_OLD", 0x02: "LSM303D", 0x04: "AK8963", 0x05: "BMM150", 0x06: "LSM9DS1",
                 0x07: "HMC5883", 0x08: "LIS3MDL", 0x09: "AK09916", 0x0A: "IST8310", 0x0B: "ICM20948",
                 0x0C: "MMC3416", 0x0D: "QMC5883L", 0x0E: "MAG3110", 0x0F: "SITL", 0x10: "IST8308",
                 0x11: "RM3100", 0x13: "MMC5983", 0x14: "AK09918", 0x15: "AK09915", 0x16: "QMC5883P",
                 0x17: "BMM350", 0x18: "IIS2MDC"}
BUS_TYPES = {1: "I2C", 2: "SPI", 3: "DroneCAN", 4: "SITL", 5: "MSP", 6: "SERIAL"}
SLOTS = ("", "2", "3")  # COMPASS_DEV_ID / COMPASS_DEV_ID2 / COMPASS_DEV_ID3 are calibration ids 0, 1, 2
THREAD_FAILED = "cannot start compass thread"
STILL_DPS = 5    # below this the board is lying still, not being turned


def mag_progress(msg):
    return {"status": MAG_STATUS.get(msg.cal_status, msg.cal_status), "completion_pct": msg.completion_pct,
            "attempt": msg.attempt}


def decode_compass_id(dev_id):
    """COMPASS_DEV_ID packs bus type (bits 0-2), bus number (3-7), address (8-15) and sensor type (16-23)."""
    dev_id = int(dev_id)
    bus_type, bus, address, kind = dev_id & 7, (dev_id >> 3) & 31, (dev_id >> 8) & 255, (dev_id >> 16) & 255
    return {"dev_id": dev_id, "sensor": COMPASS_TYPES.get(kind, f"0x{kind:02X}"),
            "bus": f"{BUS_TYPES.get(bus_type, bus_type)}{bus}", "address": f"0x{address:02X}"}


def compass_slots(params):
    """The compasses the autopilot has registered, in calibration-id order, with how each is configured.
    params: {name: value}."""
    out = []
    for i, s in enumerate(SLOTS):
        dev_id = params.get(f"COMPASS_DEV_ID{s}")
        if not dev_id:
            continue
        ext = params.get("COMPASS_EXTERNAL" if i == 0 else f"COMPASS_EXTERN{s}")
        ofs = [params.get(f"COMPASS_OFS{s}_{a}") for a in "XYZ"]
        out.append({"id": i, **decode_compass_id(dev_id),
                    "use": None if params.get(f"COMPASS_USE{s}") is None else bool(params[f"COMPASS_USE{s}"]),
                    "external": None if ext is None else {0: "内置", 1: "外置", 2: "强制外置"}.get(int(ext), int(ext)),
                    "orient": params.get(f"COMPASS_ORIENT{s}"),
                    "calibrated": None if None in ofs else any(ofs)})
    return out


def start_failure(texts, params, free_bytes):
    """Diagnose a calibration the autopilot could not start, from the STATUSTEXT that followed the command."""
    if not any(THREAD_FAILED in t.lower() for t in texts):
        return None
    out = {"reason": "飞控内存不足，开不了罗盘校准线程（CompassCalibrator: Cannot start compass thread）。",
           "free_memory_bytes": free_bytes, "SCR_ENABLE": params.get("SCR_ENABLE"),
           "SCR_HEAP_SIZE": params.get("SCR_HEAP_SIZE")}
    if params.get("SCR_ENABLE"):
        heap = params.get("SCR_HEAP_SIZE")
        out["fix"] = (f"Lua 脚本引擎常驻占用 SCR_HEAP_SIZE={heap:g} 字节。" if heap else "") + \
            "先把 SCR_ENABLE 设为 0 并重启，校准完再设回 1 并重启；或在脚本能正常运行的前提下调小 SCR_HEAP_SIZE。"
    else:
        out["fix"] = "关闭不用的功能（如多余的串口协议、日志后端）释放内存后重启再试。"
    out["note"] = "开始过校准后飞控会提示 Compass calibrated requires reboot，这不代表校准成功，重启后再试即可。"
    return out


def failure_reasons(report, fit_max=None, offsets_max=None):
    """Why the autopilot rejected a calibration, in the user's terms."""
    status, reasons = report["status"], []
    if status == "FAILED_ORIENTATION":
        reasons.append("罗盘方向和飞控姿态对不上：检查 COMPASS_ORIENTn，外置 GPS 罗盘的箭头要和飞控前方一致。")
    if status == "FAILED_RADIUS":
        reasons.append("测得的磁场强度和当地地磁模型不符：附近有铁磁物体，或罗盘离电源线太近。")
    if fit_max and report["fitness"] >= fit_max:
        reasons.append(f"拟合误差 {report['fitness']:g} mGauss 未低于门槛 COMPASS_CAL_FIT={fit_max:g}：采样点散在椭球面周围，"
                       "说明转动时受到了变化的磁干扰（电脑、金属桌面、手机、通电导线）或转得太快。"
                       "离开干扰源、放慢重试；不建议直接调大门槛。")
    if offsets_max and report["offset_length"] > offsets_max:
        reasons.append(f"偏移量 {report['offset_length']:g} 超过 COMPASS_OFFS_MAX={offsets_max:g}：罗盘附近有强磁干扰。")
    if not reasons:
        reasons.append(f"飞控判为 {status}。")
    return reasons


def progress_advice(entry, now, motion_dps):
    """Turn one compass's progress, how long it has been stuck and how fast the board turns into advice."""
    pct = entry["progress"]["completion_pct"]
    stuck = now - entry.get("changed", now)
    if motion_dps is not None and motion_dps < STILL_DPS and stuck >= 5:
        return f"进度 {pct}%：飞控几乎没有转动（{motion_dps:.0f}°/s），拿起来绕各个轴慢慢翻转。"
    if stuck >= 15:
        return (f"进度 {pct}% 已经 {stuck:.0f} 秒没涨：在重复已经采过的方向，换没转过的姿态，"
                "如倒扣、左右侧立、机头朝上、机头朝下，每个姿态都绕一整圈。")
    return f"进度 {pct}%：继续缓慢翻转，让每个方向都朝下一次，直到 100%。"


def mag_report(msg):
    return {"status": MAG_STATUS.get(msg.cal_status, msg.cal_status), "autosaved": bool(msg.autosaved),
            "fitness": round(msg.fitness, 2), "offsets": [round(v, 1) for v in (msg.ofs_x, msg.ofs_y, msg.ofs_z)],
            "offset_length": round(math.hypot(msg.ofs_x, msg.ofs_y, msg.ofs_z), 1),
            "diagonals": [round(v, 3) for v in (msg.diag_x, msg.diag_y, msg.diag_z)],
            "scale_factor": round(getattr(msg, "scale_factor", 0) or 0, 3)}


def mag_summary(compasses, offsets_max=None, fit_max=None, now=None, motion_dps=None, stale_s=5):
    """compasses: {id: {"progress": ..., "report": ..., "seen": t, "changed": t}} -> overall state and advice.
    seen/changed are monotonic times of the last message and the last change of progress; now enables the
    stale-data and stuck-progress checks, motion_dps (how fast the board turns) the lying-still check."""
    out = {"compasses": {}}
    for k, v in sorted(compasses.items()):
        row = {key: value for key, value in v.items() if key in ("progress", "report", "device")}
        if now is not None and "seen" in v:
            row["age_s"] = round(now - v["seen"], 1)
        if "report" in v and v["report"]["status"] != "SUCCESS":
            row["why"] = failure_reasons(v["report"], fit_max, offsets_max)
        out["compasses"][str(k)] = row
    if motion_dps is not None:
        out["motion_dps"] = round(motion_dps, 1)
    reports = [v["report"] for v in compasses.values() if "report" in v]
    if not compasses:
        out["state"] = "waiting"
        out["advice"] = "还没收到校准进度。确认已 start，且飞控开始转动采样。"
    elif reports and len(reports) == len(compasses):
        ok = all(r["status"] == "SUCCESS" for r in reports)
        out["state"] = "success" if ok else "failed"
        advice = []
        if ok and not all(r["autosaved"] for r in reports):
            advice.append("校准成功但未自动保存，调用 action=accept 保存。")
        if ok:
            advice.append("保存后需要重启飞控才会使用新偏移（reboot_autopilot）。")
        else:
            advice.append("校准失败，原因见各罗盘的 why；处理后用 action=start 重新校准。")
        if offsets_max and any(r["offset_length"] > offsets_max for r in reports):
            advice.append(f"有罗盘偏移超过 COMPASS_OFFS_MAX={offsets_max:g}，附近可能有强磁干扰。")
        out["advice"] = " ".join(advice)
    else:
        out["state"] = "running"
        running = [v for v in compasses.values() if "progress" in v and "report" not in v]
        slowest = min(running, key=lambda v: v["progress"]["completion_pct"], default=None)
        if slowest is None:
            out["advice"] = "部分罗盘已出结果，等其余罗盘的进度。"
        elif now is not None and now - slowest.get("seen", now) > stale_s:
            out["advice"] = (f"已经 {now - slowest['seen']:.0f} 秒没收到进度消息，显示的进度可能是旧的；"
                             "检查数传链路，或用 get_live_state 看连接是否在线。")
        else:
            out["advice"] = progress_advice(slowest, now if now is not None else 0, motion_dps)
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
