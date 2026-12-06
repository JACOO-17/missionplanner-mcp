"""Automatic DataFlash log checks in the spirit of Mission Planner's Auto Analysis.

Each check returns OK / WARN / FAIL / NA with a one-line Chinese summary and the numbers behind it.
Thresholds follow ArduPilot's wiki guidance (vibration, compassmot) and Mission Planner's EKF colours.
"""
import math
import re
from collections import Counter, defaultdict

from . import logtools

OK, WARN, FAIL, NA = "OK", "WARN", "FAIL", "NA"
RANK = {NA: 0, OK: 1, WARN: 2, FAIL: 3}
VIBE_WARN, VIBE_BAD = 30, 60  # m/s/s
FAILSAFES = {5: "遥控失控保护", 6: "电池失控保护", 8: "地面站失控保护", 9: "围栏失控保护", 12: "碰撞检测",
             16: "EKF 检查", 17: "EKF 导航失控保护", 24: "推力不足"}
ALARMING = re.compile(r"failsafe|crash|thrust loss|glitch|ekf variance|lane switch|bad (?:gyro|accel|compass)|"
                      r"compass inconsistent|potential thrust loss|vibration compensation|low battery|"
                      r"critical battery|radio fs|gcs fs", re.I)


def check(name, status, summary, **details):
    return {"check": name, "status": status, "summary": summary, "details": details}


def percentile(values, q):
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(q * len(ordered)))]


def fit(xs, ys):
    """Least-squares slope and intercept of ys against xs."""
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx == 0:
        return 0.0, my
    slope = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    return slope, my - slope * mx


def instance(msg, *names):
    return next((getattr(msg, a) for a in names if hasattr(msg, a)), 0)


def collect(log):
    data = defaultdict(list)
    params, current = {}, None
    wanted = ["PARM", "VIBE", "MAG", "BAT", "GPS", "XKF4", "NKF4", "POWR", "PM", "ERR", "MSG"]
    log.rewind()
    while (msg := log.recv_match(type=wanted)) is not None:
        kind = msg.get_type()
        t = getattr(msg, "TimeUS", 0) / 1e6
        if kind == "PARM":
            params[msg.Name] = msg.Value
        elif kind == "VIBE":
            imu = instance(msg, "IMU")
            clips = [getattr(msg, c) for c in ("Clip", "Clip0", "Clip1", "Clip2") if hasattr(msg, c)]
            data["vibe"].append((t, imu, msg.VibeX, msg.VibeY, msg.VibeZ, clips))
        elif kind == "MAG":
            data["mag"].append((t, instance(msg, "I"), msg.MagX, msg.MagY, msg.MagZ,
                                (getattr(msg, "OfsX", 0), getattr(msg, "OfsY", 0), getattr(msg, "OfsZ", 0)), current))
        elif kind == "BAT" and instance(msg, "Inst", "Instance", "I") == 0:
            current = msg.Curr if math.isfinite(msg.Curr) else None
            data["bat"].append((t, msg.Volt, msg.Curr, getattr(msg, "Res", None)))
        elif kind == "GPS" and instance(msg, "I") == 0:
            data["gps"].append((t, int(msg.Status), int(msg.NSats), msg.HDop))
        elif kind in ("XKF4", "NKF4"):
            ratios = {f: getattr(msg, f) for f in ("SV", "SP", "SH", "SM", "SVT") if hasattr(msg, f)}
            data["ekf"].append((t, instance(msg, "C"), ratios, getattr(msg, "FS", 0), getattr(msg, "TS", 0)))
        elif kind == "POWR":
            data["powr"].append((t, msg.Vcc, int(getattr(msg, "Flags", 0))))
        elif kind == "PM":
            loops = getattr(msg, "NLoop", getattr(msg, "NL", 0))
            data["pm"].append((t, msg.NLon, loops, getattr(msg, "Load", None), getattr(msg, "MaxT", None)))
        elif kind == "ERR":
            data["err"].append((t, msg.Subsys, msg.ECode))
        elif kind == "MSG":
            data["msg"].append((t, msg.Message.rstrip("\0")))
    return data, params


def vibration(data):
    rows = data["vibe"]
    if not rows:
        return check("振动", NA, "日志里没有 VIBE 记录（LOG_BITMASK 需包含 IMU）。")
    per_axis = {axis: [r[2 + i] for r in rows] for i, axis in enumerate("XYZ")}
    p95 = {axis: round(percentile(v, .95), 1) for axis, v in per_axis.items()}
    peak = {axis: round(max(v), 1) for axis, v in per_axis.items()}
    clips = defaultdict(list)
    for _, imu, *_, values in rows:
        for i, value in enumerate(values):
            clips[imu if len(values) == 1 else i].append(value)
    clipping = {f"IMU{k}": int(max(v) - min(v)) for k, v in clips.items()}
    worst = max(p95.values())
    clipped = sum(clipping.values())
    status = FAIL if worst > VIBE_BAD or clipped > 100 else WARN if worst > VIBE_WARN or clipped else OK
    summary = f"95% 时间振动不超过 {worst} m/s²（建议 <{VIBE_WARN}，>{VIBE_BAD} 会影响定位）"
    if clipped:
        summary += f"；加速度计削顶 {clipped} 次，需加强减振"
    return check("振动", status, summary, p95_ms2=p95, peak_ms2=peak, clipping=clipping)



def compass(data, params):
    rows = data["mag"]
    if not rows:
        return check("罗盘", NA, "日志里没有 MAG 记录。")
    results, statuses = {}, []
    limit = params.get("COMPASS_OFFS_MAX", 1800)
    for inst in sorted({r[1] for r in rows}):
        mine = [r for r in rows if r[1] == inst]
        field = [math.sqrt(x * x + y * y + z * z) for _, _, x, y, z, _, _ in mine]
        mean = sum(field) / len(field)
        swing = (max(field) - min(field)) / mean if mean else 0
        offsets = max(abs(o) for r in mine for o in r[5])
        info = {"field_mean_mgauss": round(mean), "field_min_max": [round(min(field)), round(max(field))],
                "field_swing_pct": round(swing * 100, 1), "max_offset": round(offsets)}
        status, notes = OK, []
        if not 150 <= mean <= 750:
            status = WARN
            notes.append(f"平均磁场 {mean:.0f} mGauss 不在 150–750，可能未校准或附近有磁铁")
        if swing > .35:
            status = FAIL
            notes.append(f"磁场强度波动 {swing:.0%}（>35%）")
        elif swing > .25:
            status = max(status, WARN, key=RANK.get)
            notes.append(f"磁场强度波动 {swing:.0%}（>25%）")
        if offsets >= limit:
            status = FAIL
            notes.append(f"偏移量 {offsets:.0f} 达到 COMPASS_OFFS_MAX={limit:.0f}")
        elif offsets > 600:
            status = max(status, WARN, key=RANK.get)
            notes.append(f"偏移量 {offsets:.0f} 偏大（>600），罗盘可能离电源线或金属太近")
        # Field strength does not change when the vehicle turns, so its trend against motor current is
        # interference. This is a lower bound: compassmot (stationary, full vector) can only read higher.
        paired = [(r[6], f) for r, f in zip(mine, field) if r[6] is not None]
        if paired and max(p[0] for p in paired) - min(p[0] for p in paired) >= 2:
            currents = [p[0] for p in paired]
            slope, intercept = fit(currents, [p[1] for p in paired])
            per_amp = abs(slope)
            interference = per_amp * max(currents) / intercept * 100 if intercept > 0 else 0
            info.update(interference_pct=round(interference, 1), mgauss_per_amp=round(per_amp, 2),
                        max_current_a=round(max(currents), 1))
            # compassmot guidance: under 30% fine, 31-60% grey zone, over 60% bad.
            if interference > 60:
                status = FAIL
                notes.append(f"电机电流干扰至少 {interference:.0f}%（>60%），把罗盘/GPS 移离电调和动力线")
            elif interference > 30:
                status = max(status, WARN, key=RANK.get)
                notes.append(f"电机电流干扰至少 {interference:.0f}%（30–60% 灰区）")
        else:
            info["interference_pct"] = None
            notes.append("电流变化不足 2 A，无法评估电机干扰")
        info["notes"] = notes
        results[f"MAG{inst}"] = info
        statuses.append(status)
    status = max(statuses, key=RANK.get)
    first = results[next(iter(results))]
    summary = "；".join(n for r in results.values() for n in r["notes"]) or \
        f"磁场 {first['field_mean_mgauss']} mGauss，波动 {first['field_swing_pct']}%，偏移 {first['max_offset']}"
    return check("罗盘", status, summary, **results)


def gps(data, errors, texts):
    rows = data["gps"]
    if not rows:
        return check("GPS", NA, "日志里没有 GPS 记录。")
    fixed = [r for r in rows if r[1] >= 3]
    if not fixed:
        return check("GPS", FAIL, "整份日志 GPS 都没有 3D 定位。", fix_counts=dict(Counter(r[1] for r in rows)))
    first = rows.index(fixed[0])
    after = rows[first:]
    losses = sum(1 for a, b in zip(after, after[1:]) if a[1] >= 3 > b[1])
    sats = min(r[2] for r in after)
    hdops = [r[3] for r in after if r[1] >= 3]
    high_hdop = sum(1 for h in hdops if h > 2) / len(hdops)
    glitches = [t for t in texts if "glitch" in t[1].lower()]
    gps_errors = [e for e in errors if e[1] == 11 and e[2]]
    status = FAIL if losses or glitches or gps_errors else WARN if sats < 6 or max(hdops) > 2 else OK
    parts = [f"首次定位后最少 {sats} 颗星，HDOP 最大 {max(hdops):.2f}"]
    if losses:
        parts.append(f"丢失 3D 定位 {losses} 次")
    if glitches:
        parts.append(f"GPS 跳点 {len(glitches)} 次")
    return check("GPS", status, "，".join(parts), first_fix_s=round(fixed[0][0] - rows[0][0], 1), fix_losses=losses,
                 min_satellites=sats, max_hdop=round(max(hdops), 2), hdop_over_2_pct=round(high_hdop * 100, 1),
                 glitch_messages=[t[1] for t in glitches][:10])


def ekf(data, errors, texts):
    rows = data["ekf"]
    if not rows:
        return check("EKF", NA, "日志里没有 XKF4/NKF4 记录。")
    peaks, over = defaultdict(float), 0
    for _, core, ratios, _, _ in rows:
        for name, value in ratios.items():
            if math.isfinite(value):
                peaks[f"{name}[{core}]"] = max(peaks[f"{name}[{core}]"], value)
        if any(v > .8 for v in ratios.values() if math.isfinite(v)):
            over += 1
    faults = sum(1 for r in rows if r[3])
    timeouts = sum(1 for r in rows if int(r[4]) & 0x0F)  # position, velocity, height, magnetometer; airspeed/drag bits are normal without those sensors
    worst_name, worst = max(peaks.items(), key=lambda kv: kv[1])
    failsafe = [e for e in errors if e[1] in (16, 17) and e[2]]
    lanes = [t[1] for t in texts if "lane" in t[1].lower()]
    share = over / len(rows)
    status = FAIL if failsafe or share > .01 else WARN if worst > .5 or faults or lanes else OK
    summary = f"创新比最大 {worst_name}={worst:.2f}（MP：<0.5 绿，0.5–0.8 橙，>0.8 红），超过 0.8 的记录占 {share:.1%}"
    if failsafe:
        summary += "；触发过 EKF 失控保护"
    if lanes:
        summary += f"；EKF 切换核心 {len(lanes)} 次"
    return check("EKF", status, summary, peak_test_ratios={k: round(v, 2) for k, v in sorted(peaks.items())},
                 records_over_0_8=over, fault_records=faults, timeout_records=timeouts, lane_switches=lanes[:10])


def battery(data, params, errors):
    rows = [r for r in data["bat"] if math.isfinite(r[1]) and r[1] > 0]
    if not rows:
        return check("电池", NA, "日志里没有有效的 BAT 电压。")
    volts = [r[1] for r in rows]
    amps = [r[2] for r in rows if math.isfinite(r[2])]
    rest = max(volts)
    sag = (rest - min(volts)) / rest
    low, crit = params.get("BATT_LOW_VOLT", 0), params.get("BATT_CRT_VOLT", 0)
    failsafe = [e for e in errors if e[1] == 6 and e[2]]
    info = {"voltage_min_max": [round(min(volts), 2), round(rest, 2)], "sag_pct": round(sag * 100, 1),
            "current_max_a": round(max(amps), 1) if amps else None, "batt_low_volt": low or None,
            "batt_crt_volt": crit or None}
    if amps and max(amps) - min(amps) >= 2:
        slope, _ = fit([r[2] for r in rows if math.isfinite(r[2])], [r[1] for r in rows if math.isfinite(r[2])])
        info["internal_resistance_ohm"] = round(max(-slope, 0), 4)
    resistance = [r[3] for r in rows if r[3] is not None and math.isfinite(r[3]) and r[3] > 0]
    if resistance:
        info["autopilot_estimated_resistance_ohm"] = round(resistance[-1], 4)
    status = FAIL if failsafe or (crit and min(volts) < crit) else \
        WARN if (low and min(volts) < low) or sag > .15 else OK
    summary = f"电压 {min(volts):.2f}–{rest:.2f} V，最大压降 {sag:.0%}"
    if amps:
        summary += f"，最大电流 {max(amps):.1f} A"
    if failsafe:
        summary += "；触发过电池失控保护"
    elif crit and min(volts) < crit:
        summary += f"；低于 BATT_CRT_VOLT {crit} V"
    elif low and min(volts) < low:
        summary += f"；低于 BATT_LOW_VOLT {low} V"
    elif sag > .15:
        summary += "；压降超过 15%，电池内阻大或线材偏细"
    return check("电池", status, summary, **info)


def board_power(data):
    rows = data["powr"]
    if not rows:
        return check("飞控供电", NA, "日志里没有 POWR 记录。")
    vcc = [r[1] for r in rows if r[1] > 0]
    flags = 0
    for r in rows:
        flags |= r[2]
    overcurrent = bool(flags & 24)
    if not vcc:
        return check("飞控供电", NA, "POWR 记录里没有 Vcc。")
    spread = max(vcc) - min(vcc)
    status = FAIL if min(vcc) < 4.3 or overcurrent else WARN if min(vcc) < 4.6 or spread > .3 else OK
    summary = f"Vcc {min(vcc):.2f}–{max(vcc):.2f} V"
    if overcurrent:
        summary += "；外设供电过流"
    elif status != OK:
        summary += "；电压偏低或波动大，检查电源模块和舵机/外设负载"
    return check("飞控供电", status, summary, vcc_min_max=[round(min(vcc), 2), round(max(vcc), 2)],
                 usb_connected=bool(flags & 4), overcurrent=overcurrent)


def performance(data):
    rows = data["pm"]
    if not rows:
        return check("CPU 与主循环", NA, "日志里没有 PM 记录。")
    loops = sum(r[2] for r in rows)
    slow = sum(r[1] for r in rows)
    share = slow / loops if loops else 0
    loads = [r[3] / 10 for r in rows if r[3] is not None]
    peak = max(loads) if loads else None
    status = WARN if share > .05 or (peak is not None and peak > 80) else OK
    summary = f"超时主循环 {share:.1%}" + (f"，CPU 负载最高 {peak:.0f}%" if peak is not None else "")
    return check("CPU 与主循环", status, summary, long_loops_pct=round(share * 100, 2),
                 max_load_pct=peak, max_loop_us=max((r[4] for r in rows if r[4] is not None), default=None))


def events(errors, texts):
    active = [e for e in errors if e[2]]
    named = [{"t_s": round(e[0], 1), "subsystem": logtools.ERROR_SUBSYSTEMS.get(e[1], e[1]), "code": e[2]}
             for e in active]
    alarms = [{"t_s": round(t, 1), "text": text} for t, text in texts if ALARMING.search(text)]
    failsafe = [e for e in active if e[1] in FAILSAFES]
    status = FAIL if failsafe else WARN if active or alarms else OK
    summary = "没有错误码和告警消息" if status == OK else \
        f"错误码 {len(active)} 条（失控保护 {len(failsafe)} 条），告警消息 {len(alarms)} 条"
    if failsafe:
        summary += "：" + "、".join(dict.fromkeys(FAILSAFES[e[1]] for e in failsafe))
    return check("错误与失控保护", status, summary, errors=named[:40], alarm_messages=alarms[:40])


def diagnose(path):
    with logtools.reading(path) as log:
        vehicle = logtools.vehicle_of(log)
        data, params = collect(log)
    start = min((rows[0][0] for rows in data.values() if rows), default=0)
    errors = [(t - start, s, c) for t, s, c in data["err"]]
    texts = [(t - start, m) for t, m in data["msg"]]
    checks = [vibration(data), compass(data, params), gps(data, errors, texts), ekf(data, errors, texts),
              battery(data, params, errors), board_power(data), performance(data), events(errors, texts)]
    overall = max((c["status"] for c in checks), key=RANK.get)
    counts = Counter(c["status"] for c in checks)
    return {"path": str(path), "vehicle": vehicle, "overall": overall,
            "summary": f"{counts[FAIL]} 项不通过，{counts[WARN]} 项需留意，{counts[OK]} 项正常，{counts[NA]} 项无数据",
            "checks": checks,
            "note": "阈值参考 ArduPilot 文档和 Mission Planner，船在水上的振动、电流特征与飞行器不同，结论供排查方向参考。"}

