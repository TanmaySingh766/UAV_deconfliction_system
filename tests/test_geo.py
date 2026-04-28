import math
import os
import sys
import unittest

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from conflict_checker import DroneModel, UAVDeconflictionSystem
from geo import (
    GeoFrame,
    convert_mission_to_enu,
    detect_format,
)

# Reference point: New Delhi (close enough to Connaught Place).
DELHI_LAT = 28.6139
DELHI_LON = 77.2090
DELHI_ALT = 216.0


class TestGeoFrame(unittest.TestCase):
    def setUp(self):
        self.frame = GeoFrame(DELHI_LAT, DELHI_LON, DELHI_ALT)

    def test_origin_is_zero(self):
        e, n, u = self.frame.wgs84_to_enu(DELHI_LAT, DELHI_LON, DELHI_ALT)
        self.assertAlmostEqual(e, 0.0, places=2)
        self.assertAlmostEqual(n, 0.0, places=2)
        self.assertAlmostEqual(u, 0.0, places=2)

    def test_round_trip(self):
        # 1 km east, 500 m north, 50 m up
        lat, lon, alt = self.frame.enu_to_wgs84(1000.0, 500.0, 50.0)
        e, n, u = self.frame.wgs84_to_enu(lat, lon, alt)
        self.assertAlmostEqual(e, 1000.0, places=2)
        self.assertAlmostEqual(n, 500.0, places=2)
        self.assertAlmostEqual(u, 50.0, places=2)

    def test_one_degree_north_is_about_111km(self):
        e, n, u = self.frame.wgs84_to_enu(DELHI_LAT + 1.0, DELHI_LON, DELHI_ALT)
        # 1° latitude ≈ 110.6 km at this latitude. Allow ±1 km.
        self.assertAlmostEqual(e, 0.0, delta=10.0)
        self.assertAlmostEqual(n, 110_600.0, delta=1000.0)

    def test_east_is_positive_for_eastward_offset(self):
        e, n, u = self.frame.wgs84_to_enu(DELHI_LAT, DELHI_LON + 0.001, DELHI_ALT)
        self.assertGreater(e, 0.0)

    def test_distance_between_two_gps_points(self):
        # Two points ~100 m apart should be ~100 m apart in ENU as well.
        a = self.frame.wgs84_to_enu(DELHI_LAT, DELHI_LON, DELHI_ALT)
        b = self.frame.wgs84_to_enu(DELHI_LAT + 0.0009, DELHI_LON, DELHI_ALT)
        dist = math.sqrt(sum((bi - ai) ** 2 for ai, bi in zip(a, b)))
        # 0.0009° lat ≈ 100 m
        self.assertAlmostEqual(dist, 100.0, delta=2.0)


class TestMissionFormat(unittest.TestCase):
    def test_detect_enu(self):
        mission = [{"x": 0, "y": 0, "z": 0, "time": 0}]
        self.assertEqual(detect_format(mission), "enu")

    def test_detect_wgs84(self):
        mission = [{"lat": 28.6, "lon": 77.2, "alt": 100, "time": 0}]
        self.assertEqual(detect_format(mission), "wgs84")

    def test_convert_passthrough_for_enu(self):
        mission = [{"x": 5, "y": 5, "z": 1, "time": 0}]
        out, _ = convert_mission_to_enu(mission)
        self.assertEqual(out[0]["x"], 5)
        self.assertEqual(out[0]["y"], 5)

    def test_convert_wgs84_to_enu(self):
        mission = [
            {"lat": DELHI_LAT, "lon": DELHI_LON, "alt": DELHI_ALT, "time": 0},
            {"lat": DELHI_LAT, "lon": DELHI_LON + 0.001, "alt": DELHI_ALT, "time": 10},
        ]
        out, frame = convert_mission_to_enu(mission)
        self.assertAlmostEqual(out[0]["x"], 0, places=2)
        self.assertAlmostEqual(out[0]["y"], 0, places=2)
        # ~98 m east at this latitude
        self.assertAlmostEqual(out[1]["x"], 98.0, delta=3.0)
        self.assertAlmostEqual(out[1]["y"], 0.0, delta=1.0)


class TestConflictCheckerWithGPS(unittest.TestCase):
    """End-to-end: feed real lat/lon/alt to UAVDeconflictionSystem."""

    def setUp(self):
        # Generous airframe so GPS-scale paths stay feasible
        self.system = UAVDeconflictionSystem(
            safety_radius=10.0,
            drone_model=DroneModel(max_speed_mps=30.0, max_climb_mps=10.0, max_descent_mps=10.0),
        )

    def test_gps_clear(self):
        # Two parallel flights ~200 m apart over Delhi — should be clear.
        primary = [
            {"lat": DELHI_LAT, "lon": DELHI_LON, "alt": 100, "time": 0},
            {"lat": DELHI_LAT, "lon": DELHI_LON + 0.001, "alt": 100, "time": 20},
        ]
        other = [
            [
                {"lat": DELHI_LAT + 0.002, "lon": DELHI_LON, "alt": 100, "time": 0},
                {"lat": DELHI_LAT + 0.002, "lon": DELHI_LON + 0.001, "alt": 100, "time": 20},
            ]
        ]
        result = self.system.check_conflicts(primary, other)
        self.assertEqual(result["status"], "clear")
        self.assertEqual(result["summary"]["input_format"], "wgs84")
        self.assertIn("geo_frame", result)

    def test_gps_conflict_with_wgs84_in_output(self):
        # Same point, same time → guaranteed conflict.
        primary = [
            {"lat": DELHI_LAT, "lon": DELHI_LON, "alt": 100, "time": 0},
            {"lat": DELHI_LAT + 0.001, "lon": DELHI_LON + 0.001, "alt": 100, "time": 20},
        ]
        other = [
            [
                {"lat": DELHI_LAT, "lon": DELHI_LON, "alt": 100, "time": 0},
                {"lat": DELHI_LAT + 0.001, "lon": DELHI_LON + 0.001, "alt": 100, "time": 20},
            ]
        ]
        result = self.system.check_conflicts(primary, other)
        self.assertEqual(result["status"], "conflict_detected")
        c = result["conflicts"][0]
        self.assertIn("location_wgs84", c)
        self.assertAlmostEqual(c["location_wgs84"]["lat"], DELHI_LAT, places=2)
        self.assertAlmostEqual(c["location_wgs84"]["lon"], DELHI_LON, places=2)


if __name__ == "__main__":
    unittest.main()
