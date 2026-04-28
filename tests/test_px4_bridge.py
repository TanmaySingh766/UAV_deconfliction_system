"""
Tests for px4_sitl_bridge.

We don't need a real PX4 SITL running — instead we drive the bridge via
its private _msg_to_wp / _append helpers using a fake mavlink message
class. That covers the windowing logic without any networking.
"""

import os
import sys
import unittest

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

try:
    from px4_sitl_bridge import _HAS_PYMAVLINK, PX4Bridge
except Exception:
    _HAS_PYMAVLINK = False


class FakeMsg:
    """Mimics pymavlink GLOBAL_POSITION_INT enough for _msg_to_wp."""

    def __init__(self, lat, lon, alt_m, time_boot_ms):
        self.lat = int(round(lat * 1e7))
        self.lon = int(round(lon * 1e7))
        self.alt = int(round(alt_m * 1000))
        self.time_boot_ms = int(time_boot_ms)


@unittest.skipUnless(_HAS_PYMAVLINK, "pymavlink not installed")
class TestBridgeWindowing(unittest.TestCase):
    """We instantiate the bridge but never start its thread; we exercise
    the deterministic helpers directly."""

    def setUp(self):
        # PX4Bridge.__init__ doesn't open any sockets, so this is safe.
        self.bridge = PX4Bridge(connect="udp:127.0.0.1:1", window_seconds=10.0)

    def test_msg_to_wp_extracts_position(self):
        m = FakeMsg(28.61, 77.20, 100.0, 5000)
        wp = self.bridge._msg_to_wp(m)
        self.assertAlmostEqual(wp["lat"], 28.61, places=5)
        self.assertAlmostEqual(wp["lon"], 77.20, places=5)
        self.assertAlmostEqual(wp["alt"], 100.0, places=2)
        self.assertEqual(wp["time"], 0.0)  # first sample → t=0

    def test_msg_to_wp_skips_zero_position(self):
        m = FakeMsg(0.0, 0.0, 0.0, 1000)
        self.assertIsNone(self.bridge._msg_to_wp(m))

    def test_window_trimming(self):
        # Append 30 seconds of samples; window is 10 s → only ~10 should remain.
        for i in range(30):
            wp = {"lat": 28.61, "lon": 77.20 + 0.0001 * i, "alt": 100.0, "time": float(i)}
            self.bridge._append(wp)
        # The window keeps anything with time >= last_time - 10
        last_t = self.bridge.window[-1]["time"]
        for wp in self.bridge.window:
            self.assertGreaterEqual(wp["time"], last_t - 10.0)
        self.assertLessEqual(len(self.bridge.window), 12)

    def test_strictly_increasing_time(self):
        self.bridge._append({"lat": 28.61, "lon": 77.20, "alt": 100, "time": 5.0})
        self.bridge._append({"lat": 28.61, "lon": 77.21, "alt": 100, "time": 5.0})  # same time
        ts = [wp["time"] for wp in self.bridge.window]
        self.assertGreater(ts[1], ts[0])


if __name__ == "__main__":
    unittest.main()
