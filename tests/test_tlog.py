"""Telemetry logs written the way Mission Planner and start_live record them, read back by the log tools."""
import struct
import tempfile
import unittest
from pathlib import Path

from missionplanner_mcp import logtools, tlog
from missionplanner_mcp.diagnose import diagnose
from missionplanner_mcp.flightlog import DIALECT as M

T0 = 1_780_000_000.0
LAT, LON = -35.3632, 149.1652


class Writer:
    def __init__(self, path):
        self.handle = open(path, "wb")
        self.links = {}

    def put(self, t, system, component, name, *args):
        if (system, component) not in self.links:
            self.links[(system, component)] = M.MAVLink(None, system, component)
        mav = self.links[(system, component)]
        msg = getattr(mav, name + "_encode")(*args)
        self.handle.write(struct.pack(">Q", int(t * 1e6)) + msg.pack(mav))
        mav.seq = (mav.seq + 1) % 256  # MAVLink.send() does this; pack() alone does not

    def skip(self, system, component):
        self.links[(system, component)].seq += 1  # a packet lost on the radio link

    def close(self):
        self.handle.close()


def boat_log(path):
    w = Writer(path)
    rover = (1, 1)
    w.put(T0, 255, 190, "heartbeat", M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
    for i in range(100):
        t = T0 + .2 + i * .2
        armed = 128 if i >= 20 else 0
        mode = 10 if i >= 30 else 0  # MANUAL, then AUTO
        if i % 5 == 0:
            w.put(t, *rover, "heartbeat", M.MAV_TYPE_SURFACE_BOAT, M.MAV_AUTOPILOT_ARDUPILOTMEGA, 1 | armed, mode, 4)
            w.put(t, 255, 190, "heartbeat", M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            w.put(t, 51, 68, "radio_status", 180 - i // 5, 170, 30, 40, 100, 0, 2)
        w.put(t, *rover, "gps_raw_int", int(i * 2e5), 3, int((LAT + i * 1e-5) * 1e7), int(LON * 1e7), 20000,
              90, 120, 112 if i >= 30 else 0, 0, 12)
        w.put(t, *rover, "vfr_hud", 0, 1.12 if i >= 30 else 0, 0, 30, 0, 0)
        w.put(t, *rover, "sys_status", 0, 0, 0, 500, 12400 - i * 5, 830, 70, 0, 0, 0, 0, 0, 0)
        w.put(t, 2, 1, "vfr_hud", 0, 9.9, 0, 0, 0, 0)  # another vehicle on the same link
        if i == 50:
            w.skip(*rover)
    w.put(T0 + 1, *rover, "statustext", 4, b"PreArm: test warning")
    w.put(T0 + 2, *rover, "param_value", b"CRUISE_SPEED", 2.0, 9, 2, 0)
    w.put(T0 + 3, *rover, "param_value", b"WP_RADIUS", 2.0, 9, 2, 1)
    w.put(T0 + 4, *rover, "param_value", b"CRUISE_SPEED", 2.5, 9, 2, 0)
    for seq, north in ((1, 30), (2, 60), (3, 90)):
        w.put(T0 + 5, *rover, "mission_item_int", 254, 190, seq, 3, 16, 0, 1, 0, 0, 0, 0,
              int((LAT + north * 1e-5) * 1e7), int(LON * 1e7), 0)
    w.close()


class TlogTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dir = Path(tempfile.mkdtemp(prefix="mpmcp-tlog-"))
        cls.path = cls.dir / "boat.tlog"
        boat_log(cls.path)

    def test_overview(self):
        out = logtools.overview(self.path)
        self.assertEqual((out["format"], out["vehicle"]), ("tlog", "Rover"))
        self.assertEqual([m["mode"] for m in out["mode_changes"]], ["MANUAL", "AUTO"])
        self.assertEqual(out["events"], [{"t_s": 4.0, "event": "ARMED"}])
        self.assertEqual(out["messages"][0]["text"], "PreArm: test warning")
        self.assertEqual(out["parameter_records"], 2)
        self.assertAlmostEqual(out["duration_s"], 19.8, delta=.01)
        self.assertEqual(out["link"]["packets_lost"], 1)
        self.assertEqual(out["link"]["radio"]["rssi_min_max"], [161, 180])
        self.assertAlmostEqual(out["gps"]["distance_m"], 99 * 1.112, delta=1)
        self.assertEqual(out["gps"]["max_speed_ms"], 1.12)
        self.assertEqual(out["battery"]["voltage_min_max"], [11.9, 12.4])
        self.assertEqual(out["message_types"]["VFR_HUD"]["count"], 100)  # system 2's are left out
        self.assertNotIn("9.9", str(logtools.series(self.path, ["VFR_HUD.groundspeed"])[0]))

    def test_series_parameters_and_errors(self):
        out, data = logtools.series(self.path, ["VFR_HUD.groundspeed", "SYS_STATUS.voltage_battery"], start_s=6)
        speed = out["VFR_HUD.groundspeed"]
        self.assertAlmostEqual(speed["min"], 1.12, places=5)
        self.assertAlmostEqual(speed["max"], 1.12, places=5)
        self.assertEqual(out["SYS_STATUS.voltage_battery"]["units"], "mV")
        self.assertEqual(data["VFR_HUD.groundspeed"][0][0], 6.0)
        self.assertEqual(logtools.parameters(self.path, "CRUISE"), {"CRUISE_SPEED": 2.5})
        with self.assertRaisesRegex(ValueError, "没有字段"):
            logtools.series(self.path, ["VFR_HUD.speed"])
        with self.assertRaisesRegex(ValueError, "没有 ATTITUDE"):
            logtools.series(self.path, ["ATTITUDE.roll"])
        with self.assertRaisesRegex(ValueError, "MAVLink消息"):
            logtools.series(self.path, ["GPS.Spd"])

    def test_plots_and_diagnosis_scope(self):
        stats = logtools.plot_track(self.path, self.dir / "track.png")
        self.assertEqual((stats["gps_points"], stats["mission_points"]), (100, 3))
        self.assertTrue((self.dir / "track.png").stat().st_size > 10000)
        logtools.plot(self.path, ["VFR_HUD.groundspeed"], self.dir / "speed.png")
        with self.assertRaisesRegex(ValueError, "BIN"):
            diagnose(self.path)

    def test_gcs_only_file(self):
        path = self.dir / "gcs.tlog"
        w = Writer(path)
        w.put(T0, 255, 190, "heartbeat", M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        w.close()
        with self.assertRaisesRegex(ValueError, "心跳"):
            tlog.overview(path)


if __name__ == "__main__":
    unittest.main()
