import os
import sys
import unittest

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from conflict_checker import DroneModel, UAVDeconflictionSystem
from geo import GeoFrame
from geofence import (
    check_geofence_violations,
    circular_zone,
    load_geojson_zones,
)

SAMPLE_GEOJSON = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    "data",
    "no_fly_zones_delhi.geojson",
)


class TestGeoJSONLoader(unittest.TestCase):
    def test_loads_sample_file(self):
        zones = load_geojson_zones(SAMPLE_GEOJSON)
        self.assertEqual(len(zones), 3)
        names = {z.name for z in zones}
        self.assertIn("IGI Airport CTR (5 km)", names)
        self.assertIn("Rashtrapati Bhavan VVIP Zone", names)

    def test_zone_properties_parsed(self):
        zones = load_geojson_zones(SAMPLE_GEOJSON)
        igi = next(z for z in zones if "IGI" in z.name)
        self.assertEqual(igi.severity, "CRITICAL")
        self.assertEqual(igi.kind, "airport")
        self.assertEqual(igi.max_alt_m, 1500)


class TestGeofenceIntersection(unittest.TestCase):
    def setUp(self):
        # Small square zone around (28.6, 77.2): covers ~ (28.59-28.61, 77.19-77.21)
        self.zone = circular_zone(
            "TestZone",
            centre_lat=28.60,
            centre_lon=77.20,
            radius_m=500.0,
            max_alt_m=200.0,
            severity="CRITICAL",
        )

    def test_path_outside_zone_no_violation(self):
        mission = [
            {"lat": 28.50, "lon": 77.10, "alt": 50, "time": 0},
            {"lat": 28.51, "lon": 77.11, "alt": 50, "time": 30},
        ]
        v = check_geofence_violations(mission, [self.zone])
        self.assertEqual(v, [])

    def test_path_through_zone_flagged(self):
        # Goes from west of centre to east of centre, straight through.
        mission = [
            {"lat": 28.60, "lon": 77.18, "alt": 50, "time": 0},
            {"lat": 28.60, "lon": 77.22, "alt": 50, "time": 60},
        ]
        v = check_geofence_violations(mission, [self.zone])
        self.assertEqual(len(v), 1)
        self.assertEqual(v[0]["zone_name"], "TestZone")
        self.assertEqual(v[0]["severity"], "CRITICAL")
        self.assertLess(v[0]["t_enter"], v[0]["t_exit"])

    def test_path_above_ceiling_passes(self):
        # Same path as above but at 500 m — above the zone's 200 m ceiling.
        mission = [
            {"lat": 28.60, "lon": 77.18, "alt": 500, "time": 0},
            {"lat": 28.60, "lon": 77.22, "alt": 500, "time": 60},
        ]
        v = check_geofence_violations(mission, [self.zone])
        self.assertEqual(v, [])

    def test_enu_input_with_frame(self):
        # Build an ENU mission anchored at (28.60, 77.18) and verify the
        # frame-aware path still triggers the zone.
        frame = GeoFrame(28.60, 77.18, 0.0)
        mission = [
            {"x": 0, "y": 0, "z": 50, "time": 0},
            {"x": 4000, "y": 0, "z": 50, "time": 60},  # ~4 km east → into zone
        ]
        v = check_geofence_violations(mission, [self.zone], frame=frame)
        self.assertGreaterEqual(len(v), 1)


class TestSystemIntegration(unittest.TestCase):
    """check_conflicts should surface geofence violations and flip status
    on a CRITICAL breach."""

    def setUp(self):
        zones = load_geojson_zones(SAMPLE_GEOJSON)
        self.system = UAVDeconflictionSystem(
            safety_radius=10.0,
            drone_model=DroneModel(max_speed_mps=50.0, max_climb_mps=20.0, max_descent_mps=20.0),
            no_fly_zones=zones,
        )

    def test_clear_path_no_geofence(self):
        # Far away from all sample zones (Greater Noida-ish)
        primary = [
            {"lat": 28.45, "lon": 77.50, "alt": 80, "time": 0},
            {"lat": 28.46, "lon": 77.51, "alt": 80, "time": 30},
        ]
        result = self.system.check_conflicts(primary, [])
        self.assertEqual(result["status"], "clear")
        self.assertEqual(result["summary"]["geofence_violations"], 0)
        self.assertEqual(result["summary"]["no_fly_zones_loaded"], 3)

    def test_airport_breach_flips_status(self):
        # Straight line through IGI CTR
        primary = [
            {"lat": 28.57, "lon": 77.04, "alt": 200, "time": 0},
            {"lat": 28.57, "lon": 77.15, "alt": 200, "time": 60},
        ]
        result = self.system.check_conflicts(primary, [])
        self.assertEqual(result["status"], "conflict_detected")
        self.assertGreaterEqual(result["summary"]["geofence_violations"], 1)
        self.assertTrue(result["summary"]["geofence_critical"])
        breach = result["geofence_violations"][0]
        self.assertEqual(breach["severity"], "CRITICAL")
        self.assertIn("IGI", breach["zone_name"])

    def test_warn_zone_does_not_flip_status_alone(self):
        # Crosses Connaught Place (WARN severity, max 60 m). At 30 m it breaches.
        primary = [
            {"lat": 28.6320, "lon": 77.2100, "alt": 30, "time": 0},
            {"lat": 28.6320, "lon": 77.2400, "alt": 30, "time": 60},
        ]
        result = self.system.check_conflicts(primary, [])
        # WARN-only breach should NOT flip status to conflict_detected
        self.assertEqual(result["status"], "clear")
        self.assertGreaterEqual(result["summary"]["geofence_violations"], 1)
        self.assertFalse(result["summary"]["geofence_critical"])


if __name__ == "__main__":
    unittest.main()
