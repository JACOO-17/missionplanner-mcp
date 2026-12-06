"""Turn live telemetry into a preflight health report, like Mission Planner's HUD warnings and status tab."""
from .flightlog import DIALECT as M

SENSORS = {
    "3D_GYRO": "陀螺仪", "3D_ACCEL": "加速度计", "3D_MAG": "罗盘", "ABSOLUTE_PRESSURE": "气压计",
    "DIFFERENTIAL_PRESSURE": "空速计", "GPS": "GPS", "OPTICAL_FLOW": "光流", "VISION_POSITION": "视觉定位",
    "LASER_POSITION": "激光定位", "ANGULAR_RATE_CONTROL": "角速度控制", "ATTITUDE_STABILIZATION": "姿态控制",
    "YAW_POSITION": "航向控制", "Z_ALTITUDE_CONTROL": "高度控制", "XY_POSITION_CONTROL": "位置控制",
    "MOTOR_OUTPUTS": "电机输出", "RC_RECEIVER": "遥控接收机", "3D_GYRO2": "陀螺仪2", "3D_ACCEL2": "加速度计2",
    "3D_MAG2": "罗盘2", "GEOFENCE": "围栏", "AHRS": "AHRS/EKF", "TERRAIN": "地形数据", "REVERSE_MOTOR": "电机反转",
    "LOGGING": "日志记录", "BATTERY": "电池", "PROXIMITY": "避障测距", "SATCOM": "卫星通信",
    "PREARM_CHECK": "解锁前检查", "OBSTACLE_AVOIDANCE": "避障", "PROPULSION": "推进系统",
}
BITS = {bit: e.name.replace("MAV_SYS_STATUS_SENSOR_", "").replace("MAV_SYS_STATUS_", "")
        for bit, e in M.enums["MAV_SYS_STATUS_SENSOR"].items()
        if bit & (bit - 1) == 0 and bit < M.MAV_SYS_STATUS_EXTENSION_USED}
EKF_FLAGS = {bit: e.name.removeprefix("EKF_") for bit, e in M.enums["EKF_STATUS_FLAGS"].items() if bit & (bit - 1) == 0}
FIX = {0: "无 GPS", 1: "未定位", 2: "2D", 3: "3D", 4: "DGPS", 5: "RTK 浮点", 6: "RTK 固定", 7: "静态", 8: "PPP"}
# Mission Planner's EKF window: green below 0.5, orange to 0.8, red above (EKF failsafe threshold).
EKF_WARN, EKF_BAD = 0.5, 0.8
VIBE_WARN, VIBE_BAD = 30, 60  # m/s/s, ArduPilot wiki vibration guidance


def bits(mask, names):
    return [names[b] for b in sorted(names) if mask & b]


def report(samples, now):
    """samples: {MESSAGE: (monotonic time, fields)} as kept by Live. Returns fields plus 'issues'."""
    get = lambda kind: samples.get(kind, (0, {}))[1]
    age = lambda kind: round(now - samples[kind][0], 1) if kind in samples else None
    out, issues = {}, []

    sys_ = get("SYS_STATUS")
    if sys_:
        present, enabled, healthy = (sys_["onboard_control_sensors_present"], sys_["onboard_control_sensors_enabled"],
                                     sys_["onboard_control_sensors_health"])
        sensors = []
        for bit, key in BITS.items():
            if present & bit:
                state = "未启用" if not enabled & bit else ("正常" if healthy & bit else "异常")
                sensors.append({"sensor": key, "name": SENSORS.get(key, key), "state": state})
                if state == "异常" and key != "PREARM_CHECK":
                    issues.append(f"{SENSORS.get(key, key)}异常")
        out["sensors"] = sensors
        pre = M.MAV_SYS_STATUS_PREARM_CHECK
        out["prearm_check_passed"] = bool(healthy & pre) if enabled & pre else None
        out["cpu_load_pct"] = sys_["load"] / 10
        if sys_["drop_rate_comm"]:
            out["link_drop_rate_pct"] = sys_["drop_rate_comm"] / 100
        out["sys_status_age_s"] = age("SYS_STATUS")
    else:
        issues.append("还没有收到 SYS_STATUS，无法判断传感器状态")

    gps = get("GPS_RAW_INT")
    if gps:
        sats = None if gps["satellites_visible"] == 255 else gps["satellites_visible"]
        hdop = None if gps["eph"] == 65535 else gps["eph"] / 100
        out["gps"] = {"fix": FIX.get(gps["fix_type"], gps["fix_type"]), "fix_type": gps["fix_type"],
                      "satellites": sats, "hdop": hdop}
        if gps["fix_type"] < 3:
            issues.append(f"GPS 未 3D 定位（{FIX.get(gps['fix_type'], gps['fix_type'])}）")
        elif sats is not None and sats < 6:
            issues.append(f"GPS 卫星数偏少（{sats}）")
        if hdop is not None and gps["fix_type"] >= 3 and hdop > 2:
            issues.append(f"GPS HDOP 偏大（{hdop}）")

    ekf = get("EKF_STATUS_REPORT")
    if ekf:
        variances = {k: round(ekf[k], 3) for k in ("velocity_variance", "pos_horiz_variance", "pos_vert_variance",
                                                   "compass_variance", "terrain_alt_variance") if k in ekf}
        flags = ekf["flags"]
        out["ekf"] = {"flags": bits(flags, EKF_FLAGS), "variances": variances}
        for name, value in variances.items():
            if name == "terrain_alt_variance":
                continue
            if value > EKF_WARN:
                issues.append(f"EKF {name} = {value}（>{EKF_BAD} 为红色）" if value > EKF_BAD else
                              f"EKF {name} = {value} 偏高（>{EKF_WARN}）")
        if flags & M.EKF_GPS_GLITCHING:
            issues.append("EKF 报告 GPS 跳点")
        if flags & M.EKF_UNINITIALIZED or not flags & M.EKF_ATTITUDE:
            issues.append("EKF 尚未初始化")
        elif not flags & M.EKF_POS_HORIZ_ABS:
            issues.append("EKF 还没有绝对水平位置（等 GPS 定位）")

    vib = get("VIBRATION")
    if vib:
        peak = max(vib["vibration_x"], vib["vibration_y"], vib["vibration_z"])
        clips = [vib["clipping_0"], vib["clipping_1"], vib["clipping_2"]]
        out["vibration"] = {"x": round(vib["vibration_x"], 2), "y": round(vib["vibration_y"], 2),
                            "z": round(vib["vibration_z"], 2), "clipping": clips}
        if peak > VIBE_WARN:
            issues.append(f"振动 {peak:.0f} m/s² {'过大' if peak > VIBE_BAD else '偏高'}")
        if any(clips):
            issues.append(f"加速度计削顶计数 {clips}")

    if sys_:
        volt = None if sys_["voltage_battery"] == 65535 else sys_["voltage_battery"] / 1000
        out["battery"] = {"voltage_v": volt,
                          "current_a": None if sys_["current_battery"] == -1 else sys_["current_battery"] / 100,
                          "remaining_pct": None if sys_["battery_remaining"] == -1 else sys_["battery_remaining"]}
        if out["battery"]["remaining_pct"] is not None and out["battery"]["remaining_pct"] < 20:
            issues.append(f"电池剩余 {out['battery']['remaining_pct']}%")

    power = get("POWER_STATUS")
    if power:
        vcc = power["Vcc"] / 1000
        flags = power["flags"]
        out["board_power"] = {"vcc_v": vcc, "servo_rail_v": power["Vservo"] / 1000,
                              "flags": [e.name.removeprefix("MAV_POWER_STATUS_") for b, e in
                                        M.enums["MAV_POWER_STATUS"].items() if b & (b - 1) == 0 and flags & b]}
        if vcc and not 4.5 <= vcc <= 5.5:
            issues.append(f"飞控供电 Vcc {vcc:.2f} V 不在 4.5–5.5 V")
        if flags & (M.MAV_POWER_STATUS_PERIPH_OVERCURRENT | M.MAV_POWER_STATUS_PERIPH_HIPOWER_OVERCURRENT):
            issues.append("外设供电过流")

    radio = get("RADIO_STATUS")
    if radio:
        out["radio"] = {"rssi": radio["rssi"], "remote_rssi": radio["remrssi"], "noise": radio["noise"],
                        "remote_noise": radio["remnoise"], "rx_errors": radio["rxerrors"],
                        "corrected": radio["fixed"], "tx_buffer_pct": radio["txbuf"], "age_s": age("RADIO_STATUS")}
        if radio["txbuf"] < 20:
            issues.append(f"数传发送缓冲只剩 {radio['txbuf']}%，遥测速率可能过高")
        # SiK reports RSSI in raw units; fade margin above the noise floor is what matters.
        if min(radio["rssi"] - radio["noise"], radio["remrssi"] - radio["remnoise"]) < 10:
            issues.append("数传信号余量不足 10（RSSI 接近噪声）")

    out["issues"] = issues
    return out
