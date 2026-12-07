import unittest

from missionplanner_mcp import calibration
from missionplanner_mcp.flightlog import DIALECT as M


def rc(*channels, count=8):
    values = list(channels) + [0] * (18 - len(channels))
    return M.MAVLink_rc_channels_message(0, count, *values, 255)


class CalibrationTests(unittest.TestCase):
    def test_rc_ranges_and_proposals(self):
        cal = {"min": {}, "max": {}, "last": {}, "chancount": None}
        # Sticks to both ends, switch 5 flipped, channel 6 untouched, then sticks back to centre.
        for frame in ((1102, 1500, 1500, 1500, 1000, 1500), (1898, 1500, 1094, 1500, 2000, 1500),
                      (1500, 1095, 1906, 1500, 1000, 1500), (1500, 1903, 1500, 1500, 1000, 1500),
                      (1508, 1497, 1102, 1500, 1000, 1500)):
            calibration.rc_update(cal, rc(*frame))
        params = {"RC1_MIN": 1000.0, "RC1_MAX": 2000.0, "RC1_TRIM": 1500.0, "RCMAP_THROTTLE": 3.0}
        rows, values = calibration.rc_proposals(cal, params, "Rover")
        self.assertEqual([r["channel"] for r in rows if r["moved"]], [1, 2, 3, 5])
        self.assertEqual((values["RC1_MIN"], values["RC1_MAX"], values["RC1_TRIM"]), (1102, 1898, 1508))
        self.assertEqual(values["RC3_TRIM"], 1102)  # a boat's throttle rests where it was left
        self.assertEqual((values["RC5_MIN"], values["RC5_TRIM"]), (1000, 1000))  # switch resting low is fine
        self.assertNotIn("RC6_MIN", values)
        self.assertEqual(rows[0]["current"], {"min": 1000.0, "max": 2000.0, "trim": 1500.0})
        # On a Copter the throttle channel's trim is its minimum even if the stick was left mid-way.
        cal["last"][3] = 1500
        _, copter = calibration.rc_proposals(cal, params, "Copter")
        self.assertEqual(copter["RC3_TRIM"], 1094)

    def test_rc_rejects_out_of_range(self):
        cal = {"min": {}, "max": {}, "last": {}, "chancount": None}
        for v in (700, 1900):
            calibration.rc_update(cal, rc(v))
        rows, values = calibration.rc_proposals(cal, {}, "Rover")
        self.assertIn("skipped", rows[0])
        self.assertEqual(values, {})

    def test_compass_progress_and_reports(self):
        self.assertEqual(calibration.mag_summary({})["state"], "waiting")
        progress = M.MAVLink_mag_cal_progress_message(0, 3, 2, 1, 42, [0] * 10, 0, 0, 0)
        running = {0: {"progress": calibration.mag_progress(progress)}, 1: {}}
        out = calibration.mag_summary(running)
        self.assertEqual(out["state"], "running")
        self.assertIn("42%", out["advice"])
        good = M.MAVLink_mag_cal_report_message(0, 3, 4, 0, 6.2, 120, -80, 30, 1, 1, 1, 0, 0, 0)
        bad = M.MAVLink_mag_cal_report_message(1, 3, 7, 0, 40, 900, 0, 0, 1, 1, 1, 0, 0, 0)
        done = {0: {"report": calibration.mag_report(good)}}
        out = calibration.mag_summary(done, offsets_max=850)
        self.assertEqual(out["state"], "success")
        self.assertIn("accept", out["advice"])
        self.assertEqual(out["compasses"]["0"]["report"]["offsets"], [120, -80, 30])
        out = calibration.mag_summary({**done, 1: {"report": calibration.mag_report(bad)}}, offsets_max=850)
        self.assertEqual(out["state"], "failed")
        self.assertEqual(out["compasses"]["1"]["report"]["status"], "FAILED_RADIUS")
        self.assertIn("COMPASS_OFFS_MAX", out["advice"])
        self.assertIn("磁场强度", out["compasses"]["1"]["why"][0])
        self.assertNotIn("why", out["compasses"]["0"])

    def test_fitness_failure_explained(self):
        # Seen on a Pixhawk 1 with an external IST8310: 99%, then FAILED with fitness exactly at the limit.
        report = M.MAVLink_mag_cal_report_message(0, 1, 5, 0, 16.0, 838.7, 210.1, -484.1, .892, .945, .918, 0, 0, 0)
        out = calibration.mag_summary({0: {"report": calibration.mag_report(report)}}, offsets_max=1800, fit_max=16)
        why = out["compasses"]["0"]["why"]
        self.assertEqual(len(why), 1)
        self.assertIn("拟合误差 16 mGauss 未低于门槛 COMPASS_CAL_FIT=16", why[0])

    def test_progress_advice(self):
        progress = calibration.mag_progress(M.MAVLink_mag_cal_progress_message(0, 1, 2, 1, 17, [0] * 10, 0, 0, 0))
        fresh = {0: {"progress": progress, "seen": 99.5, "changed": 80.0}}
        still = calibration.mag_summary(fresh, now=100, motion_dps=1.2)
        self.assertIn("几乎没有转动", still["advice"])
        self.assertEqual(still["compasses"]["0"]["age_s"], 0.5)
        stuck = calibration.mag_summary(fresh, now=100, motion_dps=90)
        self.assertIn("20 秒没涨", stuck["advice"])
        moving = calibration.mag_summary({0: {**fresh[0], "changed": 99}}, now=100, motion_dps=90)
        self.assertIn("继续缓慢翻转", moving["advice"])
        stale = calibration.mag_summary({0: {**fresh[0], "seen": 90}}, now=100, motion_dps=90)
        self.assertIn("10 秒没收到进度消息", stale["advice"])

    def test_compass_devices(self):
        self.assertEqual(calibration.decode_compass_id(658953),
                         {"dev_id": 658953, "sensor": "IST8310", "bus": "I2C1", "address": "0x0E"})
        self.assertEqual(calibration.decode_compass_id(658945)["bus"], "I2C0")
        params = {"COMPASS_DEV_ID": 658953, "COMPASS_USE": 1, "COMPASS_EXTERNAL": 1, "COMPASS_ORIENT": 0,
                  "COMPASS_OFS_X": 0, "COMPASS_OFS_Y": 0, "COMPASS_OFS_Z": 0,
                  "COMPASS_DEV_ID2": 658945, "COMPASS_USE2": 0, "COMPASS_EXTERN2": 0,
                  "COMPASS_OFS2_X": 3.0, "COMPASS_OFS2_Y": 0, "COMPASS_OFS2_Z": 0, "COMPASS_DEV_ID3": 0}
        slots = calibration.compass_slots(params)
        self.assertEqual([(s["id"], s["use"], s["external"], s["calibrated"]) for s in slots],
                         [(0, True, "外置", False), (1, False, "内置", True)])

    def test_thread_start_failure(self):
        texts = ["CompassCalibrator: Cannot start compass thread.", "PreArm: Compass calibrated requires reboot"]
        out = calibration.start_failure(texts, {"SCR_ENABLE": 1, "SCR_HEAP_SIZE": 44032}, 26000)
        self.assertIn("内存不足", out["reason"])
        self.assertIn("SCR_ENABLE 设为 0", out["fix"])
        self.assertIn("44032", out["fix"])
        self.assertEqual(out["free_memory_bytes"], 26000)
        self.assertIsNone(calibration.start_failure(["PreArm: Compass not calibrated"], {}, None))


if __name__ == "__main__":
    unittest.main()
