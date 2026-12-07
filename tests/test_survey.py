import math
import unittest

from missionplanner_mcp import survey
from missionplanner_mcp.mission import haversine

LAT, LON = -35.3632, 149.1652
M_LAT = 1 / 111195.08  # degrees per metre at R = 6371008.8
M_LON = M_LAT / math.cos(math.radians(LAT))


def box(w, h, x0=0, y0=0):
    """Rectangle w metres east-west, h metres north-south, south-west corner offset by (x0, y0)."""
    return [(LAT + (y0 + y) * M_LAT, LON + (x0 + x) * M_LON) for x, y in ((0, 0), (w, 0), (w, h), (0, h))]


def inside(point, polygon):
    """Ray casting in degrees, good enough for these small test shapes."""
    y, x = point
    hit = False
    for (y1, x1), (y2, x2) in zip(polygon, polygon[1:] + polygon[:1]):
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            hit = not hit
    return hit


class SurveyTests(unittest.TestCase):
    def test_rectangle_lines_follow_longest_edge(self):
        poly = box(100, 60)
        plan = survey.grid(poly, 10)
        self.assertEqual(plan["lines"], 6)
        self.assertEqual(plan["angle_deg"], 90.0)  # east-west, along the 100 m edges
        self.assertAlmostEqual(plan["area_m2"], 6000, delta=5)
        self.assertEqual(len(plan["waypoints"]), 12)
        self.assertAlmostEqual(plan["route_m"], 6 * 100 + 5 * 10, delta=1)
        # Lines are centred: 5 m in from the south and north edges, 10 m apart.
        lats = sorted({round(p[0], 7) for p in plan["waypoints"]})
        gaps = [haversine((a, LON), (b, LON)) for a, b in zip(lats, lats[1:])]
        self.assertTrue(all(abs(g - 10) < .05 for g in gaps), gaps)
        self.assertAlmostEqual(haversine((poly[0][0], LON), (lats[0], LON)), 5, delta=.05)
        # Back and forth: consecutive legs alternate direction.
        wps = plan["waypoints"]
        for i in range(0, 12, 2):
            self.assertAlmostEqual(haversine(wps[i], wps[i + 1]), 100, delta=.2)
        self.assertEqual(plan["warnings"], [])

    def test_margin_angle_and_start_corner(self):
        poly = box(100, 60)
        plan = survey.grid(poly, 20, angle=0, margin=5, start=poly[2])  # north-south lines, start at NE corner
        self.assertEqual(plan["lines"], 5)
        wps = plan["waypoints"]
        self.assertAlmostEqual(haversine(wps[0], wps[1]), 50, delta=.2)
        self.assertLess(haversine(wps[0], poly[2]), 15)
        for p in wps:
            self.assertTrue(inside(p, poly), p)

    def test_rotated_polygon_stays_inside(self):
        c = math.cos(math.radians(30)); s = math.sin(math.radians(30))
        pts = [(x * c - y * s, x * s + y * c) for x, y in ((0, 0), (200, 0), (200, 80), (0, 80))]
        poly = [(LAT + y * M_LAT, LON + x * M_LON) for x, y in pts]
        plan = survey.grid(poly, 15, margin=1)
        self.assertAlmostEqual(plan["angle_deg"], 60, delta=.1)  # bearing of the long edge
        self.assertEqual(plan["lines"], 5)
        for p in plan["waypoints"]:
            self.assertTrue(inside(p, poly), p)

    def test_concave_polygon_warns_and_narrow_polygon_gets_one_line(self):
        u_shape = [(LAT + y * M_LAT, LON + x * M_LON)
                   for x, y in ((0, 0), (100, 0), (100, 100), (70, 100), (70, 30), (30, 30), (30, 100), (0, 100))]
        plan = survey.grid(u_shape, 10, angle=90)
        self.assertTrue(plan["warnings"])
        self.assertEqual(len(plan["waypoints"]), 3 * 2 + 7 * 4)  # 3 full lines, 7 split in two
        narrow = survey.grid(box(100, 4), 10)
        self.assertEqual(narrow["lines"], 1)

    def test_rejects_bad_polygons(self):
        bowtie = [box(50, 50)[i] for i in (0, 2, 1, 3)]
        with self.assertRaisesRegex(ValueError, "交叉"):
            survey.grid(bowtie, 5)
        with self.assertRaisesRegex(ValueError, "3 个顶点"):
            survey.grid(box(50, 50)[:2], 5)
        with self.assertRaisesRegex(ValueError, "面积"):
            survey.grid([(LAT, LON), (LAT, LON), (LAT + 1e-9, LON)], 5)
        with self.assertRaisesRegex(ValueError, "放不下"):
            survey.grid(box(10, 10), 2, margin=6)


if __name__ == "__main__":
    unittest.main()
