import tempfile
import unittest
from pathlib import Path

from missionplanner_mcp import mission
from missionplanner_mcp import paramfiles
from missionplanner_mcp.server import fill_fence_counts


class MissionTests(unittest.TestCase):
    def test_command_names(self):
        self.assertEqual(mission.command_id("waypoint"), 16)
        self.assertEqual(mission.command_id("MAV_CMD_NAV_RETURN_TO_LAUNCH"), 20)
        self.assertEqual(mission.command_id("change_speed"), 178)
        self.assertEqual(mission.command_id(183), 183)
        with self.assertRaises(ValueError):
            mission.command_id("FLY_TO_MOON")

    def test_waypoints_file_round_trip(self):
        items = [mission.normalize({"command": "WAYPOINT", "lat": -35.363261, "lon": 149.16523, "frame": "GLOBAL"}, 0),
                 mission.normalize({"command": "DO_CHANGE_SPEED", "param2": 1.5}, 1),
                 mission.normalize({"command": "LOITER_TIME", "lat": -35.3625, "lon": 149.1652, "param1": 10}, 2)]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "plan.waypoints"
            mission.write_waypoints(path, items)
            self.assertTrue(path.read_text().startswith("QGC WPL 110\n0\t1\t0\t16\t"))
            self.assertEqual(mission.read_waypoints(path), items)

    def test_route_ignores_unset_home(self):
        legs = [mission.normalize({"lat": -35.3632, "lon": 149.1652}, 1),
                mission.normalize({"lat": -35.3623, "lon": 149.1652}, 2)]
        self.assertAlmostEqual(mission.route_length(legs, (0.0, 0.0))["total_m"], 100.1, delta=0.5)
        self.assertEqual(len(mission.route_length(legs, (-35.3641, 149.1652))["legs_m"]), 2)

    def test_fence_vertex_counts(self):
        vertex = lambda: mission.normalize({"command": "FENCE_POLYGON_VERTEX_INCLUSION", "lat": -35.36, "lon": 149.16}, 0)
        circle = mission.normalize({"command": "FENCE_CIRCLE_EXCLUSION", "lat": -35.36, "lon": 149.16, "param1": 20}, 0)
        items = fill_fence_counts([vertex(), vertex(), vertex(), circle, vertex(), vertex(), vertex(), vertex()])
        self.assertEqual([i["param1"] for i in items], [3, 3, 3, 20, 4, 4, 4, 4])


class ParameterFileTests(unittest.TestCase):
    def test_read_formats_and_diff(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "a.param"
            path.write_text("# comment\nCRUISE_SPEED,2.5\nWP_RADIUS 3\nSTAT_RUNTIME\t100\nbad line\n")
            values, problems = paramfiles.read_param_file(path)
            self.assertEqual(values, {"CRUISE_SPEED": 2.5, "WP_RADIUS": 3, "STAT_RUNTIME": 100})
            self.assertEqual(len(problems), 1)
            plan = paramfiles.diff({"CRUISE_SPEED": 2.0, "WP_RADIUS": 3.0, "STAT_RUNTIME": 5.0}, values)
            self.assertEqual(plan["changed"], [{"name": "CRUISE_SPEED", "current": 2.0, "file": 2.5}])
            self.assertEqual(plan["skipped_board_specific"], ["STAT_RUNTIME"])

    def test_float32_text(self):
        self.assertEqual(paramfiles.format_value(0.1), "0.1")
        self.assertEqual(paramfiles.format_value(3.0), "3")
        self.assertEqual(paramfiles.format_value(paramfiles.float32(0.15)), "0.15")


if __name__ == "__main__":
    unittest.main()
