import os
import sys
import tempfile
import unittest

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from conflict_checker import DroneModel, UAVDeconflictionSystem
from geofence import load_geojson_zones
from mavlink_replay import generate_synthetic_tlog, load_mavlink_log

SAMPLE_TLOG = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    "data",
    "sample_flight_delhi.tlog",
)
SAMPLE_GEOJSON = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    "data",
    "no_fly_zones_delhi.geojson",
)


def _make_test_waypoints():
    """A 30-second straight flight east at 100 m AGL over Delhi."""
    return [
        {"lat": 28.6139, "lon": 77.2090 + 0.001 * i, "alt": 100.0, "time": float(i)}
        for i in range(0, 31, 2)
    ]


class TestSyntheticTlog(unittest.TestCase):
    def test_round_trip(self):
        """generate → parse → identical lat/lon to 1e-7°."""
        wps = _make_test_waypoints()
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "rt.tlog")
            generate_synthetic_tlog(path, wps)
            parsed = load_mavlink_log(path)

        self.assertEqual(len(parsed), len(wps))
        for original, got in zip(wps, parsed):
            self.assertAlmostEqual(got["lat"], original["lat"], places=6)
            self.assertAlmostEqual(got["lon"], original["lon"], places=6)
            self.assertAlmostEqual(got["alt"], original["alt"], places=2)
            self.assertAlmostEqual(got["time"], original["time"], places=2)

    def test_empty_waypoints_raises(self):
        with tempfile.TemporaryDirectory() as td, self.assertRaises(ValueError):
            generate_synthetic_tlog(os.path.join(td, "x.tlog"), [])


class TestSampleTlog(unittest.TestCase):
    """Tests against the committed data/sample_flight_delhi.tlog."""

    def test_sample_exists(self):
        self.assertTrue(os.path.exists(SAMPLE_TLOG), f"Sample tlog missing: {SAMPLE_TLOG}")

    def test_sample_parses(self):
        wps = load_mavlink_log(SAMPLE_TLOG)
        self.assertGreater(len(wps), 10)
        # Should be flying near Delhi
        self.assertAlmostEqual(wps[0]["lat"], 28.6139, places=2)
        self.assertAlmostEqual(wps[0]["lon"], 77.2090, places=2)

    def test_sample_time_starts_at_zero(self):
        wps = load_mavlink_log(SAMPLE_TLOG)
        self.assertAlmostEqual(wps[0]["time"], 0.0, places=2)

    def test_sample_time_monotonic(self):
        wps = load_mavlink_log(SAMPLE_TLOG)
        for a, b in zip(wps, wps[1:]):
            self.assertLessEqual(a["time"], b["time"])


class TestReplayThroughDeconfliction(unittest.TestCase):
    """End-to-end: feed a MAVLink-loaded mission into UAVDeconflictionSystem."""

    def test_clear_replay(self):
        wps = load_mavlink_log(SAMPLE_TLOG)
        system = UAVDeconflictionSystem(
            safety_radius=10.0,
            drone_model=DroneModel(max_speed_mps=50.0, max_climb_mps=20.0, max_descent_mps=20.0),
        )
        result = system.check_conflicts(wps, [])
        self.assertEqual(result["status"], "clear")
        self.assertEqual(result["summary"]["input_format"], "wgs84")

    def test_replay_with_geofence(self):
        """Sample log starts near Rashtrapati Bhavan and flies east — that
        is inside the VVIP CRITICAL zone (ceiling 5000 m), so the engine
        must flip status to conflict_detected."""
        wps = load_mavlink_log(SAMPLE_TLOG)
        zones = load_geojson_zones(SAMPLE_GEOJSON)
        system = UAVDeconflictionSystem(
            safety_radius=10.0,
            drone_model=DroneModel(max_speed_mps=50.0, max_climb_mps=20.0, max_descent_mps=20.0),
            no_fly_zones=zones,
        )
        result = system.check_conflicts(wps, [])
        self.assertEqual(result["status"], "conflict_detected")
        self.assertEqual(result["summary"]["no_fly_zones_loaded"], 3)
        self.assertTrue(result["summary"]["geofence_critical"])
        breached = {v["zone_name"] for v in result["geofence_violations"]}
        self.assertTrue(any("Rashtrapati" in n for n in breached))


if __name__ == "__main__":
    unittest.main()
