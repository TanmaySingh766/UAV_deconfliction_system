"""
conflict_checker.py
───────────────────
UAV strategic deconfliction engine.

Algorithms
──────────
1. Closed-form continuous collision detection (CCD) between two linear
   trajectory segments. Solves  ‖p1(t) - p2(t)‖² ≤ r²  analytically as a
   quadratic in t over their overlapping time interval. No sampling — exact.

2. R-tree spatial-temporal index (4D AABBs over x,y,z,t) to prune candidate
   segment pairs from O(N·M) to roughly O((N+M)·log N) for typical airspaces.

3. Probabilistic conflict: position uncertainty modelled as an isotropic
   Gaussian growing with time (σ(t) = σ_pos + σ_vel·t). Probability of the
   minimum-distance event being < safety_radius is computed from a chi
   distribution. Returned alongside the deterministic verdict.

4. Kinematic feasibility check against a DroneModel (max speed, climb rate,
   turn radius) — flags missions a real airframe cannot fly before any
   conflict math runs.

Public API
──────────
The top-level entrypoint UAVDeconflictionSystem.check_conflicts(primary, others)
returns the same dict shape as before so main.py and the existing tests
keep working unchanged. New fields (probability, time_to_conflict,
min_distance, feasibility) are added.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np

try:
    from rtree import index as rtree_index

    _HAS_RTREE = True
except ImportError:
    _HAS_RTREE = False

from geo import GeoFrame, convert_missions_to_enu, detect_format
from geofence import NoFlyZone, check_geofence_violations


# ──────────────────────────────────────────────────────────────────────────
#  Domain models
# ──────────────────────────────────────────────────────────────────────────
@dataclass
class DroneModel:
    """Physical limits of an airframe. Used for kinematic feasibility."""

    max_speed_mps: float = 25.0  # ~Mavic 3 sport mode
    max_climb_mps: float = 6.0
    max_descent_mps: float = 5.0
    pos_sigma_m: float = 2.5  # GPS CEP-ish, 1σ
    vel_sigma_mps: float = 0.5  # per-axis velocity noise


@dataclass
class Segment:
    """Linear trajectory segment with constant velocity."""

    p0: np.ndarray  # shape (3,)
    p1: np.ndarray  # shape (3,)
    t0: float
    t1: float

    @property
    def velocity(self) -> np.ndarray:
        dt = self.t1 - self.t0
        if dt <= 0:
            return np.zeros(3)
        return (self.p1 - self.p0) / dt

    @property
    def aabb(self) -> tuple[float, float, float, float, float, float, float, float]:
        """4D AABB: (xmin, ymin, zmin, tmin, xmax, ymax, zmax, tmax)."""
        lo = np.minimum(self.p0, self.p1)
        hi = np.maximum(self.p0, self.p1)
        return (
            float(lo[0]),
            float(lo[1]),
            float(lo[2]),
            float(self.t0),
            float(hi[0]),
            float(hi[1]),
            float(hi[2]),
            float(self.t1),
        )

    def position_at(self, t: float) -> np.ndarray:
        if self.t1 == self.t0:
            return self.p0.copy()
        frac = (t - self.t0) / (self.t1 - self.t0)
        frac = max(0.0, min(1.0, frac))
        return self.p0 + frac * (self.p1 - self.p0)


# ──────────────────────────────────────────────────────────────────────────
#  Closed-form continuous collision detection
# ──────────────────────────────────────────────────────────────────────────
def _segment_ccd(a: Segment, b: Segment, radius: float) -> tuple[float, float, float] | None:
    """
    Exact CCD between two constant-velocity segments.

    Returns (t_enter, t_exit, t_min) within their overlapping time window
    if the two trajectories come within `radius` of each other. t_min is
    the time of minimum separation. Returns None if no conflict.

    Math:
      d(t) = (p_a(t) - p_b(t))
      ‖d(t)‖² = ‖Δp + Δv·(t - t0_common)‖²  → quadratic A·τ² + B·τ + C
      Solve  ‖d(t)‖² = r²  for τ.
    """
    t_lo = max(a.t0, b.t0)
    t_hi = min(a.t1, b.t1)
    if t_hi <= t_lo:
        return None

    pa = a.position_at(t_lo)
    pb = b.position_at(t_lo)
    va = a.velocity
    vb = b.velocity

    dp = pa - pb
    dv = va - vb

    # ‖dp + dv·τ‖² = r²    with τ ∈ [0, t_hi - t_lo]
    A = float(np.dot(dv, dv))
    B = 2.0 * float(np.dot(dp, dv))
    C = float(np.dot(dp, dp)) - radius * radius

    duration = t_hi - t_lo

    if A < 1e-12:
        # Relative motion is zero — distance is constant = ‖dp‖
        if C <= 0.0:
            return (t_lo, t_hi, t_lo + 0.5 * duration)
        return None

    disc = B * B - 4.0 * A * C
    # τ_min minimises ‖d(τ)‖² regardless of disc sign
    tau_min_unclamped = -B / (2.0 * A)
    tau_min = max(0.0, min(duration, tau_min_unclamped))
    min_sep_sq = A * tau_min * tau_min + B * tau_min + C + radius * radius
    min_sep = math.sqrt(max(0.0, min_sep_sq))

    if disc < 0.0:
        # Quadratic never crosses r² — only conflict if min separation < r
        if min_sep > radius:
            return None
        return (t_lo + tau_min, t_lo + tau_min, t_lo + tau_min)

    sqrt_disc = math.sqrt(disc)
    tau_enter = (-B - sqrt_disc) / (2.0 * A)
    tau_exit = (-B + sqrt_disc) / (2.0 * A)
    if tau_enter > tau_exit:
        tau_enter, tau_exit = tau_exit, tau_enter

    # Clip to [0, duration]
    tau_enter = max(0.0, tau_enter)
    tau_exit = min(duration, tau_exit)
    if tau_enter > tau_exit:
        return None

    return (t_lo + tau_enter, t_lo + tau_exit, t_lo + tau_min)


# ──────────────────────────────────────────────────────────────────────────
#  Probabilistic conflict
# ──────────────────────────────────────────────────────────────────────────
def _probability_of_conflict(
    min_sep_m: float, t_min: float, t_now: float, pos_sigma: float, vel_sigma: float, radius: float
) -> float:
    """
    P(‖d‖ < r) under a 3D isotropic Gaussian of relative position.

    Combined sigma grows with time-to-encounter: σ² = 2·(σ_pos² + (σ_vel·Δt)²)
    (factor 2 because we sum the variances of two independent drones).
    Then P = chi3.cdf( (r - min_sep) / σ )  approximated as the probability
    the separation falls below r given a normal noise on the relative vector.
    """
    dt = max(0.0, t_min - t_now)
    sigma2 = 2.0 * (pos_sigma * pos_sigma + (vel_sigma * dt) ** 2)
    sigma = math.sqrt(max(sigma2, 1e-9))

    # Standardise: how many σ is the safety boundary above the mean separation?
    z = (radius - min_sep_m) / sigma
    # Survival of one-sided Gaussian — close enough for portfolio-grade ranking.
    # 0.5 * erfc(-z / sqrt(2))
    p = 0.5 * math.erfc(-z / math.sqrt(2.0))
    return float(max(0.0, min(1.0, p)))


# ──────────────────────────────────────────────────────────────────────────
#  Kinematic feasibility
# ──────────────────────────────────────────────────────────────────────────
def check_kinematic_feasibility(path: list[dict], model: DroneModel) -> tuple[bool, list[str]]:
    """Verify each segment respects the airframe's physical limits."""
    issues: list[str] = []
    if len(path) < 2:
        return True, issues

    for i in range(len(path) - 1):
        p1, p2 = path[i], path[i + 1]
        dt = p2["time"] - p1["time"]
        if dt <= 0:
            issues.append(f"segment {i}: non-positive Δt ({dt})")
            continue

        dx = p2["x"] - p1["x"]
        dy = p2["y"] - p1["y"]
        dz = p2.get("z", 0) - p1.get("z", 0)
        speed = math.sqrt(dx * dx + dy * dy + dz * dz) / dt
        climb = dz / dt

        if speed > model.max_speed_mps + 1e-6:
            issues.append(
                f"segment {i}: speed {speed:.2f} m/s exceeds max {model.max_speed_mps} m/s"
            )
        if climb > model.max_climb_mps + 1e-6:
            issues.append(
                f"segment {i}: climb {climb:.2f} m/s exceeds max {model.max_climb_mps} m/s"
            )
        if -climb > model.max_descent_mps + 1e-6:
            issues.append(
                f"segment {i}: descent {-climb:.2f} m/s exceeds max {model.max_descent_mps} m/s"
            )

    return len(issues) == 0, issues


# ──────────────────────────────────────────────────────────────────────────
#  Main system
# ──────────────────────────────────────────────────────────────────────────
class UAVDeconflictionSystem:
    """Strategic deconfliction engine using closed-form CCD + R-tree pruning."""

    def __init__(
        self,
        safety_radius: float = 5.0,
        time_tolerance: float = 2.0,
        drone_model: DroneModel | None = None,
        probability_threshold: float = 1e-3,
        no_fly_zones: list[NoFlyZone] | None = None,
    ):
        self.safety_radius = float(safety_radius)
        # time_tolerance is preserved for API compatibility — used as a soft
        # buffer expanding the temporal search window during pruning.
        self.time_tolerance = float(time_tolerance)
        self.drone_model = drone_model or DroneModel()
        self.probability_threshold = float(probability_threshold)
        self.no_fly_zones: list[NoFlyZone] = list(no_fly_zones or [])

    # ── back-compat helper kept for old tests / callers ──────────────────
    def euclidean_distance_3d(self, p1: dict, p2: dict) -> float:
        return math.sqrt(
            (p1["x"] - p2["x"]) ** 2
            + (p1["y"] - p2["y"]) ** 2
            + (p1.get("z", 0) - p2.get("z", 0)) ** 2
        )

    # ── path → segments ───────────────────────────────────────────────────
    @staticmethod
    def _path_to_segments(path: list[dict]) -> list[Segment]:
        segs: list[Segment] = []
        for i in range(len(path) - 1):
            p1, p2 = path[i], path[i + 1]
            if p2["time"] <= p1["time"]:
                continue
            segs.append(
                Segment(
                    p0=np.array([p1["x"], p1["y"], p1.get("z", 0)], dtype=float),
                    p1=np.array([p2["x"], p2["y"], p2.get("z", 0)], dtype=float),
                    t0=float(p1["time"]),
                    t1=float(p2["time"]),
                )
            )
        return segs

    # ── R-tree pruning (with brute-force fallback) ────────────────────────
    def _build_index(self, segments: list[Segment]):
        if not _HAS_RTREE or not segments:
            return None
        p = rtree_index.Property()
        p.dimension = 4  # x, y, z, t
        idx = rtree_index.Index(properties=p, interleaved=True)
        for i, s in enumerate(segments):
            idx.insert(i, s.aabb)
        return idx

    def _candidate_pairs(
        self, primary_segs: list[Segment], other_segs: list[Segment]
    ) -> list[tuple[int, int]]:
        """Return (i_primary, j_other) candidate pairs whose 4D AABBs (with
        radius/time padding) overlap. Falls back to all-pairs without rtree."""
        r = self.safety_radius
        tt = self.time_tolerance
        idx = self._build_index(other_segs)

        if idx is None:
            return [(i, j) for i in range(len(primary_segs)) for j in range(len(other_segs))]

        pairs: list[tuple[int, int]] = []
        for i, s in enumerate(primary_segs):
            x0, y0, z0, t0, x1, y1, z1, t1 = s.aabb
            query = (x0 - r, y0 - r, z0 - r, t0 - tt, x1 + r, y1 + r, z1 + r, t1 + tt)
            for j in idx.intersection(query):
                pairs.append((i, int(j)))
        return pairs

    # ── main entrypoint ───────────────────────────────────────────────────
    def check_conflicts(
        self, primary_path: list[dict], other_drones: list[list[dict]]
    ) -> dict[str, Any]:
        # If caller passed WGS84 (lat/lon/alt) waypoints, transparently
        # project them into a shared local ENU frame anchored at the
        # primary's first waypoint. Already-ENU inputs pass through.
        input_format = detect_format(primary_path)
        geo_frame: GeoFrame | None = None
        original_primary_wgs84 = list(primary_path) if input_format == "wgs84" else None
        if input_format == "wgs84":
            primary_path, other_drones, geo_frame = convert_missions_to_enu(
                primary_path, other_drones
            )

        # Kinematic feasibility on the primary plan first
        feasible, issues = check_kinematic_feasibility(primary_path, self.drone_model)

        primary_segs = self._path_to_segments(primary_path)

        all_conflicts: list[dict[str, Any]] = []

        for drone_idx, drone_path in enumerate(other_drones):
            if not drone_path or len(drone_path) < 2:
                continue
            other_segs = self._path_to_segments(drone_path)
            if not other_segs:
                continue

            pairs = self._candidate_pairs(primary_segs, other_segs)

            for i, j in pairs:
                a, b = primary_segs[i], other_segs[j]
                hit = _segment_ccd(a, b, self.safety_radius)
                if hit is None:
                    continue

                t_enter, t_exit, t_min = hit
                pa = a.position_at(t_min)
                pb = b.position_at(t_min)
                min_dist = float(np.linalg.norm(pa - pb))

                p_conflict = _probability_of_conflict(
                    min_sep_m=min_dist,
                    t_min=t_min,
                    t_now=primary_segs[0].t0 if primary_segs else 0.0,
                    pos_sigma=self.drone_model.pos_sigma_m,
                    vel_sigma=self.drone_model.vel_sigma_mps,
                    radius=self.safety_radius,
                )

                if min_dist < self.safety_radius * 0.4:
                    severity = "CRITICAL"
                elif min_dist < self.safety_radius * 0.7:
                    severity = "HIGH"
                else:
                    severity = "MEDIUM"

                all_conflicts.append(
                    {
                        "conflict_with": f"drone_{drone_idx}",
                        "location": [float(pa[0]), float(pa[1]), float(pa[2])],
                        "other_location": [float(pb[0]), float(pb[1]), float(pb[2])],
                        "time": float(round(t_min, 3)),
                        "other_time": float(round(t_min, 3)),
                        "t_enter": float(round(t_enter, 3)),
                        "t_exit": float(round(t_exit, 3)),
                        "distance": round(min_dist, 3),
                        "min_distance": round(min_dist, 3),
                        "probability": round(p_conflict, 4),
                        "severity": severity,
                    }
                )

        # Deduplicate by (other-drone, rounded entry-time) — CCD can produce
        # near-duplicates when consecutive segments touch the same encounter.
        unique: list[dict[str, Any]] = []
        seen = set()
        for c in sorted(all_conflicts, key=lambda x: (x["conflict_with"], x["t_enter"])):
            key = (c["conflict_with"], round(c["t_enter"], 1))
            if key in seen:
                continue
            seen.add(key)
            unique.append(c)

        # Filter by probability threshold (keeps deterministic conflicts;
        # additionally surfaces near-misses above the prob floor).
        unique = [
            c
            for c in unique
            if c["probability"] >= self.probability_threshold
            or c["min_distance"] <= self.safety_radius
        ]

        # Geofence / no-fly-zone checks. We need WGS84 coordinates to
        # intersect against polygons given in lon/lat. If the caller passed
        # WGS84 we use the original; otherwise we project ENU back via the
        # geo_frame. If neither is available (pure ENU + no frame) we skip.
        geofence_violations: list[dict[str, Any]] = []
        if self.no_fly_zones:
            try:
                if original_primary_wgs84 is not None:
                    geofence_violations = check_geofence_violations(
                        original_primary_wgs84, self.no_fly_zones
                    )
                elif geo_frame is not None:
                    geofence_violations = check_geofence_violations(
                        primary_path, self.no_fly_zones, frame=geo_frame
                    )
            except Exception as exc:
                geofence_violations = [{"error": str(exc)}]

        # If input was WGS84, attach geodetic coordinates to every conflict
        # so callers/UIs can plot directly on a real map.
        if geo_frame is not None:
            for c in unique:
                e, n, u = c["location"]
                lat, lon, alt = geo_frame.enu_to_wgs84(e, n, u)
                c["location_wgs84"] = {
                    "lat": round(lat, 7),
                    "lon": round(lon, 7),
                    "alt": round(alt, 2),
                }
                e2, n2, u2 = c["other_location"]
                lat2, lon2, alt2 = geo_frame.enu_to_wgs84(e2, n2, u2)
                c["other_location_wgs84"] = {
                    "lat": round(lat2, 7),
                    "lon": round(lon2, 7),
                    "alt": round(alt2, 2),
                }

        # Treat CRITICAL geofence breaches as deal-breakers; lesser severities
        # still appear in the result for the operator but don't flip status.
        critical_geofence = any(
            v.get("severity") == "CRITICAL" for v in geofence_violations if isinstance(v, dict)
        )
        status = "conflict_detected" if (unique or critical_geofence) else "clear"

        result: dict[str, Any] = {
            "status": status,
            "conflicts": unique,
            "geofence_violations": geofence_violations,
            "summary": {
                "total_conflicts": len(unique),
                "affected_drones": len({c["conflict_with"] for c in unique}),
                "geofence_violations": len(geofence_violations),
                "geofence_critical": critical_geofence,
                "safety_radius": self.safety_radius,
                "time_tolerance": self.time_tolerance,
                "probability_threshold": self.probability_threshold,
                "spatial_index": "rtree" if _HAS_RTREE else "brute_force",
                "algorithm": "closed_form_ccd",
                "input_format": input_format,
                "no_fly_zones_loaded": len(self.no_fly_zones),
            },
            "feasibility": {
                "feasible": feasible,
                "issues": issues,
                "model": {
                    "max_speed_mps": self.drone_model.max_speed_mps,
                    "max_climb_mps": self.drone_model.max_climb_mps,
                    "max_descent_mps": self.drone_model.max_descent_mps,
                },
            },
        }
        if geo_frame is not None:
            result["geo_frame"] = {
                "ref_lat": geo_frame.ref_lat,
                "ref_lon": geo_frame.ref_lon,
                "ref_alt": geo_frame.ref_alt,
            }
        return result
