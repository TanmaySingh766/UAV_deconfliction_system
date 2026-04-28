import os
import sys
import unittest

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np

from conflict_checker import (
    DroneModel,
    Segment,
    UAVDeconflictionSystem,
    _segment_ccd,
    check_kinematic_feasibility,
)


class TestConflictChecker(unittest.TestCase):
    def setUp(self):
        # Generous airframe limits so the legacy scenarios stay feasible.
        self.model = DroneModel(max_speed_mps=100.0, max_climb_mps=50.0, max_descent_mps=50.0)
        self.system = UAVDeconflictionSystem(
            safety_radius=5.0, time_tolerance=1.0, drone_model=self.model
        )

    # ── Backwards-compatible behaviour ───────────────────────────────────
    def test_no_conflict(self):
        primary = [{"x": 0, "y": 0, "z": 0, "time": 0}, {"x": 10, "y": 0, "z": 0, "time": 10}]
        others = [[{"x": 0, "y": 20, "z": 0, "time": 0}, {"x": 10, "y": 20, "z": 0, "time": 10}]]
        result = self.system.check_conflicts(primary, others)
        self.assertEqual(result["status"], "clear")
        self.assertEqual(len(result["conflicts"]), 0)

    def test_conflict_detected(self):
        primary = [{"x": 0, "y": 0, "z": 0, "time": 0}, {"x": 10, "y": 10, "z": 0, "time": 10}]
        others = [[{"x": 1, "y": 1, "z": 0, "time": 1}, {"x": 11, "y": 11, "z": 0, "time": 11}]]
        result = self.system.check_conflicts(primary, others)
        self.assertEqual(result["status"], "conflict_detected")
        self.assertGreater(len(result["conflicts"]), 0)

    def test_distance_calculation(self):
        p1 = {"x": 0, "y": 0, "z": 0}
        p2 = {"x": 3, "y": 4, "z": 0}
        self.assertEqual(self.system.euclidean_distance_3d(p1, p2), 5.0)

    # ── New: CCD catches what sampling misses ────────────────────────────
    def test_ccd_catches_high_speed_crossing(self):
        """
        Two drones cross paths at the origin at t=10. Each is sampled only
        every 10 s. The legacy sample-based detector misses this entirely;
        closed-form CCD must catch it.
        """
        primary = [{"x": -100, "y": 0, "z": 5, "time": 0}, {"x": 100, "y": 0, "z": 5, "time": 20}]
        others = [[{"x": 0, "y": -100, "z": 5, "time": 0}, {"x": 0, "y": 100, "z": 5, "time": 20}]]
        result = self.system.check_conflicts(primary, others)
        self.assertEqual(result["status"], "conflict_detected")
        c = result["conflicts"][0]
        self.assertAlmostEqual(c["time"], 10.0, places=1)
        self.assertLess(c["min_distance"], 1e-3)
        # Probability is < 1.0 because velocity-noise inflates σ over the
        # 10 s look-ahead — that's the whole point of probabilistic conflict.
        self.assertGreater(c["probability"], 0.5)

    def test_segment_ccd_returns_none_when_far(self):
        a = Segment(np.array([0.0, 0.0, 0.0]), np.array([10.0, 0.0, 0.0]), 0.0, 10.0)
        b = Segment(np.array([0.0, 100.0, 0.0]), np.array([10.0, 100.0, 0.0]), 0.0, 10.0)
        self.assertIsNone(_segment_ccd(a, b, radius=5.0))

    def test_segment_ccd_returns_window_when_close(self):
        a = Segment(np.array([-50.0, 0.0, 0.0]), np.array([50.0, 0.0, 0.0]), 0.0, 10.0)
        b = Segment(np.array([0.0, -50.0, 0.0]), np.array([0.0, 50.0, 0.0]), 0.0, 10.0)
        hit = _segment_ccd(a, b, radius=5.0)
        self.assertIsNotNone(hit)
        t_enter, t_exit, t_min = hit
        self.assertLess(t_enter, t_min)
        self.assertLess(t_min, t_exit)
        self.assertAlmostEqual(t_min, 5.0, places=2)

    # ── New: probability scales with proximity ───────────────────────────
    def test_probability_higher_for_closer_pass(self):
        primary = [{"x": 0, "y": 0, "z": 0, "time": 0}, {"x": 100, "y": 0, "z": 0, "time": 20}]
        # Direct hit
        close = [[{"x": 50, "y": -50, "z": 0, "time": 0}, {"x": 50, "y": 50, "z": 0, "time": 20}]]
        # 4 m miss — inside safety radius but not zero
        glance = [[{"x": 50, "y": -50, "z": 4, "time": 0}, {"x": 50, "y": 50, "z": 4, "time": 20}]]

        r_close = self.system.check_conflicts(primary, close)
        r_glance = self.system.check_conflicts(primary, glance)
        self.assertGreater(
            r_close["conflicts"][0]["probability"], r_glance["conflicts"][0]["probability"]
        )

    # ── New: kinematic feasibility ───────────────────────────────────────
    def test_infeasible_speed_flagged(self):
        slow_model = DroneModel(max_speed_mps=5.0)
        # 100 m in 1 s = 100 m/s — way over 5 m/s max
        fast_path = [{"x": 0, "y": 0, "z": 0, "time": 0}, {"x": 100, "y": 0, "z": 0, "time": 1}]
        feasible, issues = check_kinematic_feasibility(fast_path, slow_model)
        self.assertFalse(feasible)
        self.assertTrue(any("speed" in i for i in issues))

    def test_feasibility_in_result(self):
        slow_system = UAVDeconflictionSystem(
            safety_radius=5.0, drone_model=DroneModel(max_speed_mps=1.0)
        )
        primary = [{"x": 0, "y": 0, "z": 0, "time": 0}, {"x": 100, "y": 0, "z": 0, "time": 10}]
        result = slow_system.check_conflicts(primary, [])
        self.assertFalse(result["feasibility"]["feasible"])

    # ── New: clear scenario marks summary correctly ──────────────────────
    def test_summary_metadata(self):
        primary = [{"x": 0, "y": 0, "z": 0, "time": 0}, {"x": 10, "y": 0, "z": 0, "time": 10}]
        result = self.system.check_conflicts(primary, [])
        self.assertEqual(result["summary"]["algorithm"], "closed_form_ccd")
        self.assertIn(result["summary"]["spatial_index"], {"rtree", "brute_force"})


if __name__ == "__main__":
    unittest.main()
