import struct
import unittest

from missionplanner_mcp import paramfiles


def pack(rows, defaults=None):
    """Build an @PARAM/param.pck the way ArduPilot does: shared name prefixes, padding zeros between entries."""
    codes = {2: (1, "b"), 4: (2, "h"), 6: (3, "i"), 9: (4, "f")}
    magic = paramfiles.PCK_MAGIC_DEFAULTS if defaults else paramfiles.PCK_MAGIC
    out, last = bytearray(struct.pack("<HHH", magic, len(rows), len(rows))), b""
    for i, (name, value, kind) in enumerate(rows):
        name = name.encode()
        common = 0
        while common < min(len(name), len(last), 15) and name[common] == last[common]:
            common += 1
        suffix = name[common:]
        ptype, fmt = codes[kind]
        has_default = bool(defaults and name.decode() in defaults)
        out += bytes([ptype | (0x10 if has_default else 0), ((len(suffix) - 1) << 4) | common]) + suffix
        out += struct.pack("<" + fmt, value)
        if has_default:
            out += struct.pack("<" + fmt, defaults[name.decode()])
        if i == 1:
            out += b"\0\0\0"  # padding so the next entry starts in a new block
        last = name
    return bytes(out)


class ParamPackTests(unittest.TestCase):
    ROWS = [("COMPASS_OFS_X", 12.5, 9), ("COMPASS_OFS_Y", -3.25, 9), ("COMPASS_USE", 1, 2),
            ("SCR_ENABLE", 1, 2), ("SCR_HEAP_SIZE", 44032, 6), ("SERVO1_FUNCTION", 94, 4)]

    def test_parse_packed_table(self):
        table = paramfiles.parse_param_pck(pack(self.ROWS))
        self.assertEqual(table["count"], 6)
        self.assertEqual(table["params"], [(n, float(v), k) for n, v, k in self.ROWS])

    def test_parse_with_defaults(self):
        table = paramfiles.parse_param_pck(pack(self.ROWS, defaults={"SCR_ENABLE": 0, "SERVO1_FUNCTION": 0}))
        self.assertEqual([r[1] for r in table["params"]], [12.5, -3.25, 1, 1, 44032, 94])

    def test_rejects_damaged_files(self):
        good = pack(self.ROWS)
        with self.assertRaises(ValueError):
            paramfiles.parse_param_pck(b"\x00\x01" + good[2:])  # wrong magic
        with self.assertRaises(ValueError):
            paramfiles.parse_param_pck(good[:-2])  # cut inside a value
        with self.assertRaises(ValueError):
            paramfiles.parse_param_pck(good[:6] + good[6:20])  # fewer entries than the header says


class ImportFilterTests(unittest.TestCase):
    def test_calibration_skipped_only_when_asked(self):
        current = {"INS_ACCOFFS_X": 0.0, "COMPASS_OFS_X": 0.0, "COMPASS_USE2": 1.0, "CRUISE_SPEED": 2.0,
                   "SCR_HEAP_SIZE": 44032.0, "RC1_MIN": 1100.0, "AHRS_ORIENTATION": 0.0}
        old_board = {"INS_ACCOFFS_X": 0.03, "COMPASS_OFS_X": 1477.5, "COMPASS_USE2": 0.0, "CRUISE_SPEED": 3.0,
                     "SCR_HEAP_SIZE": 60000.0, "RC1_MIN": 1095.0, "AHRS_ORIENTATION": 4.0,
                     "COMPASS_DEV_ID": 658945.0, "INS_ACC_ID": 2753028.0, "INS_ACC1_CALTEMP": 40.5,
                     "INS_TCAL1_ENABLE": 1.0, "AHRS_TRIM_X": 0.03, "COMPASS_EXTERNAL": 0.0}
        same_board = paramfiles.diff(current, old_board)
        self.assertIn("COMPASS_OFS_X", [c["name"] for c in same_board["changed"]])
        self.assertNotIn("skipped_calibration", same_board)
        new_board = paramfiles.diff(current, old_board, exclude_calibration=True)
        self.assertEqual(sorted(c["name"] for c in new_board["changed"]),
                         ["AHRS_ORIENTATION", "CRUISE_SPEED", "RC1_MIN", "SCR_HEAP_SIZE"])
        self.assertEqual(new_board["skipped_calibration"],
                         ["AHRS_TRIM_X", "COMPASS_EXTERNAL", "COMPASS_OFS_X", "COMPASS_USE2", "INS_ACC1_CALTEMP",
                          "INS_ACCOFFS_X", "INS_TCAL1_ENABLE"])
        self.assertEqual(new_board["skipped_board_specific"], ["COMPASS_DEV_ID", "INS_ACC_ID"])


if __name__ == "__main__":
    unittest.main()
