"""Automatic log diagnosis on synthetic DataFlash logs, and the live preflight health report."""
import math
import struct
import tempfile
import unittest
from pathlib import Path

from missionplanner_mcp.diagnose import diagnose
from missionplanner_mcp.flightlog import DIALECT as M
from missionplanner_mcp import health

TYPES = {"Q": "Q", "B": "B", "H": "H", "h": "h", "I": "I", "i": "i", "f": "f", "Z": "64s", "N": "16s",
         "c": "h", "C": "H", "L": "i"}
SCALE = {"c": 100, "C": 100, "L": 1e7}
FORMATS = {  # name: (type id, format, columns)
    "MSG": (200, "QZ", "TimeUS,Message"),
    "PARM": (201, "QNf", "TimeUS,Name,Value"),
    "VIBE": (202, "QBfffI", "TimeUS,IMU,VibeX,VibeY,VibeZ,Clip"),
    "MAG": (203, "QBhhhhhh", "TimeUS,I,MagX,MagY,MagZ,OfsX,OfsY,OfsZ"),
    "BAT": (204, "QBfff", "TimeUS,Inst,Volt,Curr,CurrTot"),
    "GPS": (205, "QBBIHBCLLf", "TimeUS,I,Status,GMS,GWk,NSats,HDop,Lat,Lng,Spd"),
    "XKF4": (206, "QBcccccIBI", "TimeUS,C,SV,SP,SH,SM,SVT,FS,TS,SS"),
    "POWR": (207, "QffH", "TimeUS,Vcc,VServo,Flags"),
    "PM": (208, "QHHIH", "TimeUS,NLon,NLoop,MaxT,Load"),
    "ERR": (209, "QBB", "TimeUS,Subsys,ECode"),
}


class DataFlash:
    def __init__(self):
        self.out = bytearray()
        for name, (type_id, fmt, columns) in FORMATS.items():
            length = 3 + struct.calcsize("<" + "".join(TYPES[c] for c in fmt))
            self.out += b"\xa3\x95\x80" + struct.pack("<BB4s16s64s", type_id, length, name.encode(),
                                                      fmt.encode(), columns.encode())

    def add(self, name, *values):
        type_id, fmt, _ = FORMATS[name]
        packed = []
        for c, v in zip(fmt, values):
            if c in SCALE:
                v = int(round(v * SCALE[c]))
            elif isinstance(v, str):
                v = v.encode()
            elif c in "BHhIi":
                v = int(round(v))
            packed.append(v)
        self.out += bytes([0xA3, 0x95, type_id]) + struct.pack("<" + "".join(TYPES[c] for c in fmt), *packed)

    def save(self, folder, name):
        path = Path(folder) / name
        path.write_bytes(self.out)
        return path


def flight(bad):
    log = DataFlash()
    log.add("MSG", 1_000_000, "ArduRover V4.8.0")
    for name, value in (("BATT_LOW_VOLT", 10.5), ("BATT_CRT_VOLT", 10.0), ("COMPASS_OFFS_MAX", 1800)):
        log.add("PARM", 1_000_000, name, value)
    for i in range(600):  # 60 s at 10 Hz
        t = 2_000_000 + i * 100_000
        throttle = 0.5 + 0.5 * math.sin(i / 30)  # current sweeps 0..20 A
        current = 20 * throttle
        log.add("BAT", t, 0, (12.6 - (0.2 if bad else 0.01) * current), current, current * i / 36)
        field = 400 + (14 if bad else 0) * current  # bad: +280 mGauss at 20 A, i.e. 70 %
        heading = i / 50  # turning: the body-frame vector rotates, its strength does not
        log.add("MAG", t, 0, field * math.cos(heading), field * math.sin(heading), 0,
                700 if bad else 40, -30, 25)
        vibe = 70 if bad else 6
        log.add("VIBE", t, 0, vibe, vibe * .8, vibe * .5, i // 5 if bad else 0)
        lost = bad and 300 <= i < 310
        log.add("GPS", t, 0, 1 if lost else 3, 302_400_000 + i * 100, 2340, 5 if bad else 14, 2.6 if bad else 0.8,
                -35.36 + i * 1e-6, 149.16, 1.5)
        ratio = 1.2 if bad and 200 <= i < 260 else 0.2
        log.add("XKF4", t, 0, ratio, ratio, 0.1, 0.1, 0.0, 0, 48, 0)
        log.add("POWR", t, 4.2 if bad else 5.05, 5.0, 8 if bad and i == 100 else 1)
        if i % 10 == 0:
            log.add("PM", t, 30 if bad else 1, 400, 30_000, 950 if bad else 300)
    if bad:
        log.add("ERR", 40_000_000, 6, 1)  # battery failsafe
        log.add("MSG", 40_000_000, "GPS Glitch or Compass error")
    return log


class DiagnoseTests(unittest.TestCase):
    def run_diagnose(self, bad):
        with tempfile.TemporaryDirectory() as tmp:
            result = diagnose(flight(bad).save(tmp, "00000001.BIN"))
        return result, {c["check"]: c for c in result["checks"]}

    def test_healthy_log_passes_every_check(self):
        result, checks = self.run_diagnose(bad=False)
        self.assertEqual(result["vehicle"], "Rover")
        self.assertEqual({c["status"] for c in checks.values()}, {"OK"}, checks)
        # Turning the boat rotates the body-frame field; that is not motor interference.
        self.assertLess(checks["罗盘"]["details"]["MAG0"]["interference_pct"], 5)
        self.assertAlmostEqual(checks["电池"]["details"]["internal_resistance_ohm"], 0.01, 3)
        self.assertEqual(checks["EKF"]["details"]["timeout_records"], 0)  # airspeed/drag bits are normal

    def test_bad_log_fails_with_reasons(self):
        result, checks = self.run_diagnose(bad=True)
        self.assertEqual(result["overall"], "FAIL")
        for name in ("振动", "罗盘", "GPS", "EKF", "电池", "飞控供电", "错误与失控保护"):
            self.assertEqual(checks[name]["status"], "FAIL", (name, checks[name]))
        self.assertEqual(checks["CPU 与主循环"]["status"], "WARN")
        mag = checks["罗盘"]["details"]["MAG0"]
        self.assertAlmostEqual(mag["interference_pct"], 70, delta=3)
        self.assertEqual(checks["GPS"]["details"]["fix_losses"], 1)
        self.assertGreater(checks["振动"]["details"]["clipping"]["IMU0"], 100)
        self.assertIn("电池失控保护", checks["错误与失控保护"]["summary"])


class HealthTests(unittest.TestCase):
    def test_preflight_report_names_problems(self):
        gyro, mag, prearm = M.MAV_SYS_STATUS_SENSOR_3D_GYRO, M.MAV_SYS_STATUS_SENSOR_3D_MAG, M.MAV_SYS_STATUS_PREARM_CHECK
        samples = {
            "SYS_STATUS": (9, {"onboard_control_sensors_present": gyro | mag | prearm,
                               "onboard_control_sensors_enabled": gyro | mag | prearm,
                               "onboard_control_sensors_health": gyro, "load": 312, "voltage_battery": 11800,
                               "current_battery": 250, "battery_remaining": 15, "drop_rate_comm": 0}),
            "GPS_RAW_INT": (9, {"fix_type": 3, "satellites_visible": 5, "eph": 250}),
            "EKF_STATUS_REPORT": (9, {"flags": 1 | 2 | 8, "velocity_variance": 0.1, "pos_horiz_variance": 0.9,
                                      "pos_vert_variance": 0.1, "compass_variance": 0.6, "terrain_alt_variance": 0}),
            "RADIO_STATUS": (9, {"rssi": 80, "remrssi": 60, "noise": 75, "remnoise": 40, "rxerrors": 3,
                                 "fixed": 1, "txbuf": 10}),
        }
        out = health.report(samples, 10)
        self.assertFalse(out["prearm_check_passed"])
        self.assertIn("罗盘异常", out["issues"])
        text = " ".join(out["issues"])
        for words in ("卫星数偏少", "HDOP", "pos_horiz_variance", "compass_variance", "绝对水平位置",
                      "电池剩余 15%", "发送缓冲", "信号余量"):
            self.assertIn(words, text)
        self.assertEqual(out["cpu_load_pct"], 31.2)


if __name__ == "__main__":
    unittest.main()
