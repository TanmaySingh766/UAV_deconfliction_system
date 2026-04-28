"""
Property-based test: closed-form CCD ≡ dense-sampling reference for any
random pair of trajectories — except in the boundary ambiguity zone where
the two methods are *expected* to disagree (that gap is exactly why CCD
exists).

We:
  1. generate two random linear segments,
  2. compute the *true* minimum separation analytically,
  3. compute a dense-sample (1 ms) reference verdict,
  4. run our CCD verdict,
  5. assert the two agree whenever the true min-separation is at least 1 m
     clear of the safety boundary on either side.
"""

from __future__ import annotations

import math
import os
import sys
import unittest

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np

try:
    from hypothesis import given, settings
    from hypothesis import strategies as st

    HAVE_HYPOTHESIS = True
except ImportError:
    HAVE_HYPOTHESIS = False

from conflict_checker import Segment, _segment_ccd


def _true_min_sep(a: Segment, b: Segment) -> float:
    """Analytic minimum separation between two constant-velocity segments
    over their overlapping time window — used as ground truth."""
    t_lo = max(a.t0, b.t0)
    t_hi = min(a.t1, b.t1)
    if t_hi <= t_lo:
        return float("inf")
    pa = a.position_at(t_lo)
    pb = b.position_at(t_lo)
    dp = pa - pb
    dv = a.velocity - b.velocity
    A = float(np.dot(dv, dv))
    B = 2.0 * float(np.dot(dp, dv))
    C = float(np.dot(dp, dp))
    duration = t_hi - t_lo
    if A < 1e-12:
        return math.sqrt(max(0.0, C))
    tau = -B / (2.0 * A)
    tau = max(0.0, min(duration, tau))
    return math.sqrt(max(0.0, A * tau * tau + B * tau + C))


def _dense_sample_conflict(a: Segment, b: Segment, radius: float, dt: float = 0.001) -> bool:
    """1 ms dense sampling reference."""
    t_lo = max(a.t0, b.t0)
    t_hi = min(a.t1, b.t1)
    if t_hi <= t_lo:
        return False
    n = max(2, int((t_hi - t_lo) / dt) + 1)
    for k in range(n):
        t = t_lo + (t_hi - t_lo) * k / (n - 1)
        if np.linalg.norm(a.position_at(t) - b.position_at(t)) <= radius:
            return True
    return False


@unittest.skipUnless(HAVE_HYPOTHESIS, "hypothesis not installed")
class TestCCDProperty(unittest.TestCase):
    """Verify CCD agrees with a brute-force reference outside the boundary
    ambiguity band."""

    @given(
        ax0=st.floats(-100, 100, allow_nan=False, allow_infinity=False),
        ay0=st.floats(-100, 100, allow_nan=False, allow_infinity=False),
        ax1=st.floats(-100, 100, allow_nan=False, allow_infinity=False),
        ay1=st.floats(-100, 100, allow_nan=False, allow_infinity=False),
        bx0=st.floats(-100, 100, allow_nan=False, allow_infinity=False),
        by0=st.floats(-100, 100, allow_nan=False, allow_infinity=False),
        bx1=st.floats(-100, 100, allow_nan=False, allow_infinity=False),
        by1=st.floats(-100, 100, allow_nan=False, allow_infinity=False),
        duration=st.floats(1.0, 30.0, allow_nan=False),
    )
    @settings(max_examples=120, deadline=None)
    def test_ccd_matches_dense_sampling(self, ax0, ay0, ax1, ay1, bx0, by0, bx1, by1, duration):
        radius = 5.0
        a = Segment(np.array([ax0, ay0, 0.0]), np.array([ax1, ay1, 0.0]), 0.0, duration)
        b = Segment(np.array([bx0, by0, 0.0]), np.array([bx1, by1, 0.0]), 0.0, duration)

        true_min = _true_min_sep(a, b)
        # Boundary ambiguity zone: skip when min-sep is within 1 m of r,
        # because dense-sampling and CCD legitimately disagree by O(dt·v).
        if abs(true_min - radius) < 1.0:
            return

        ccd_hit = _segment_ccd(a, b, radius) is not None
        ref_hit = _dense_sample_conflict(a, b, radius, dt=0.005)
        self.assertEqual(ccd_hit, ref_hit, f"CCD={ccd_hit} ref={ref_hit} true_min={true_min:.3f}")


if __name__ == "__main__":
    unittest.main()
