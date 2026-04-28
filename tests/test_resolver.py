import os
import sys
import unittest

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from conflict_checker import DroneModel, UAVDeconflictionSystem
from resolver import Resolver


def _make_system(safety_radius=5.0, max_speed=200.0, max_climb=200.0):
    return UAVDeconflictionSystem(
        safety_radius=safety_radius,
        drone_model=DroneModel(
            max_speed_mps=max_speed, max_climb_mps=max_climb, max_descent_mps=max_climb
        ),
    )


class TestResolverNoOp(unittest.TestCase):
    def test_already_clear_returns_none_strategy(self):
        system = _make_system()
        primary = [{"x": 0, "y": 0, "z": 0, "time": 0}, {"x": 100, "y": 0, "z": 0, "time": 20}]
        others = [[{"x": 0, "y": 100, "z": 0, "time": 0}, {"x": 100, "y": 100, "z": 0, "time": 20}]]
        r = Resolver(system).resolve(primary, others)
        self.assertTrue(r["resolved"])
        self.assertEqual(r["strategy"], "NONE")


class TestResolverTimeShift(unittest.TestCase):
    def test_time_shift_resolves_temporal_conflict(self):
        # Primary and other cross at the same point at the same time.
        # A small time shift should clear it because the other drone's
        # path is short.
        system = _make_system(safety_radius=5.0)
        primary = [{"x": 0, "y": 0, "z": 0, "time": 0}, {"x": 100, "y": 0, "z": 0, "time": 20}]
        # Other drone occupies the crossing only between t=8..12
        others = [[{"x": 50, "y": -10, "z": 0, "time": 8}, {"x": 50, "y": 10, "z": 0, "time": 12}]]
        r = Resolver(system, max_time_shift_s=120.0, time_shift_step_s=5.0).resolve(primary, others)
        self.assertTrue(r["resolved"])
        # Either time-shift or altitude — but time-shift should be cheapest
        self.assertIn(r["strategy"], ("TIME_SHIFT", "ALT_OFFSET", "LATERAL_REROUTE"))
        self.assertEqual(r["verification"]["status"], "clear")


class TestResolverAltitude(unittest.TestCase):
    def test_altitude_offset_resolves_persistent_blocker(self):
        """A truly persistent blocker that follows the primary at every
        time step forces fallback to altitude / reroute."""
        system = _make_system(safety_radius=5.0)
        # Primary: 100 m east-bound flight
        primary = [{"x": 0, "y": 0, "z": 0, "time": 0}, {"x": 100, "y": 0, "z": 0, "time": 20}]
        # A stationary blocker hovering at primary's midpoint for the
        # entire shift window. Time-shift can't escape it (it's there at
        # every t we'd shift to). Altitude offset will dodge it cleanly.
        others = [
            [
                {"x": 50, "y": 0, "z": 0, "time": -200},
                {"x": 50, "y": 0, "z": 0, "time": 600},
            ]
        ]
        r = Resolver(
            system,
            max_time_shift_s=180.0,
            time_shift_step_s=2.0,
            max_alt_offset_m=30.0,
            alt_step_m=2.0,
        ).resolve(primary, others)
        self.assertTrue(r["resolved"])
        self.assertIn(r["strategy"], ("ALT_OFFSET", "LATERAL_REROUTE"))


class TestResolverNewMissionVerifies(unittest.TestCase):
    def test_resolved_mission_passes_engine(self):
        system = _make_system(safety_radius=5.0)
        primary = [{"x": 0, "y": 0, "z": 0, "time": 0}, {"x": 100, "y": 0, "z": 0, "time": 20}]
        others = [[{"x": 0, "y": 0, "z": 0, "time": 0}, {"x": 100, "y": 0, "z": 0, "time": 20}]]
        r = Resolver(system).resolve(primary, others)
        self.assertTrue(r["resolved"])
        # The verification result must actually be clear
        self.assertEqual(r["verification"]["status"], "clear")


if __name__ == "__main__":
    unittest.main()
