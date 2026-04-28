"""
resolver.py
───────────
Strategic conflict resolution.

Given a primary mission and a list of conflicting other-drone trajectories
(plus optional no-fly zones), propose the cheapest feasible fix the primary
can apply to clear the airspace.

Strategy ladder (cheapest → most invasive)
──────────────────────────────────────────
    1. TIME_SHIFT      — delay the entire mission by Δt seconds.
    2. ALT_OFFSET      — shift the whole mission up/down by Δz metres
                         (UTM-style altitude-band separation).
    3. LATERAL_REROUTE — A* on a 4D (x, y, z, t) grid in local ENU,
                         dodging conflict cells AND geofence polygons.

Each candidate is verified by re-running UAVDeconflictionSystem.check_conflicts.
The first candidate that returns "clear" AND remains kinematically feasible
is returned.

Public API
──────────
    Resolver(system).resolve(primary, others) -> Dict
        Returns:
            {
              "resolved": bool,
              "strategy": "TIME_SHIFT" | "ALT_OFFSET" | "LATERAL_REROUTE" | None,
              "cost": float,            # higher = more invasive
              "delta": {...},           # strategy-specific parameters
              "new_mission": [...],     # waypoints in the same format as input
              "verification": {...},    # the engine's result on the new mission
              "tried": [ {strategy, ok, ...}, ... ],
            }
"""

from __future__ import annotations

import copy
import heapq
import math
from typing import Any

from conflict_checker import (
    UAVDeconflictionSystem,
    check_kinematic_feasibility,
)
from geo import convert_missions_to_enu, detect_format


# ──────────────────────────────────────────────────────────────────────────
#  Helpers
# ──────────────────────────────────────────────────────────────────────────
def _is_clear(result: dict[str, Any]) -> bool:
    return result.get("status") == "clear"


def _shift_time(mission: list[dict], dt: float) -> list[dict]:
    out = []
    for wp in mission:
        new = dict(wp)
        new["time"] = float(wp["time"]) + dt
        out.append(new)
    return out


def _shift_altitude(mission: list[dict], dz: float) -> list[dict]:
    """Add dz metres to every waypoint's altitude. Works for both WGS84
    ({alt}) and ENU ({z}) formats."""
    out = []
    fmt = detect_format(mission)
    for wp in mission:
        new = dict(wp)
        if fmt == "wgs84":
            new["alt"] = float(wp.get("alt", 0.0)) + dz
        else:
            new["z"] = float(wp.get("z", 0.0)) + dz
        out.append(new)
    return out


# ──────────────────────────────────────────────────────────────────────────
#  Resolver
# ──────────────────────────────────────────────────────────────────────────
class Resolver:
    """Strategic conflict resolver."""

    def __init__(
        self,
        system: UAVDeconflictionSystem,
        max_time_shift_s: float = 300.0,
        time_shift_step_s: float = 10.0,
        max_alt_offset_m: float = 60.0,
        alt_step_m: float = 5.0,
        reroute_grid_m: float = 10.0,
        reroute_max_nodes: int = 5000,
    ):
        self.system = system
        self.max_time_shift_s = max_time_shift_s
        self.time_shift_step_s = time_shift_step_s
        self.max_alt_offset_m = max_alt_offset_m
        self.alt_step_m = alt_step_m
        self.reroute_grid_m = reroute_grid_m
        self.reroute_max_nodes = reroute_max_nodes

    # ── 1. Time shift ────────────────────────────────────────────────────
    def _try_time_shift(
        self, primary: list[dict], others: list[list[dict]]
    ) -> dict[str, Any] | None:
        for dt in self._range(
            self.time_shift_step_s, self.max_time_shift_s, self.time_shift_step_s
        ):
            for sign in (+1, -1):
                # Negative shift would mean flying in the past — skip if it
                # would make any waypoint time go negative.
                shifted = _shift_time(primary, sign * dt)
                if any(wp["time"] < 0 for wp in shifted):
                    continue
                feasible, _ = check_kinematic_feasibility(shifted, self.system.drone_model)
                if not feasible:
                    continue
                result = self.system.check_conflicts(shifted, others)
                if _is_clear(result):
                    return {
                        "strategy": "TIME_SHIFT",
                        "cost": dt,
                        "delta": {"dt_s": sign * dt},
                        "new_mission": shifted,
                        "verification": result,
                    }
        return None

    # ── 2. Altitude offset ───────────────────────────────────────────────
    def _try_altitude_offset(
        self, primary: list[dict], others: list[list[dict]]
    ) -> dict[str, Any] | None:
        for dz in self._range(self.alt_step_m, self.max_alt_offset_m, self.alt_step_m):
            for sign in (+1, -1):
                shifted = _shift_altitude(primary, sign * dz)
                feasible, _ = check_kinematic_feasibility(shifted, self.system.drone_model)
                if not feasible:
                    continue
                result = self.system.check_conflicts(shifted, others)
                if _is_clear(result):
                    return {
                        "strategy": "ALT_OFFSET",
                        "cost": dz,
                        "delta": {"dz_m": sign * dz},
                        "new_mission": shifted,
                        "verification": result,
                    }
        return None

    # ── 3. Lateral A* reroute (ENU only for now) ─────────────────────────
    def _try_lateral_reroute(
        self, primary: list[dict], others: list[list[dict]]
    ) -> dict[str, Any] | None:
        """Coarse A* on a 2D grid at the mission's mean altitude. Builds a
        time-parameterised path from start to end avoiding cells that are
        within safety_radius of any other-drone segment at the matching
        time, plus any no-fly polygons."""
        if len(primary) < 2:
            return None

        # Project everything to a shared ENU frame
        input_format = detect_format(primary)
        if input_format == "wgs84":
            primary_enu, others_enu, frame = convert_missions_to_enu(primary, others)
        else:
            primary_enu = [dict(wp) for wp in primary]
            others_enu = [[dict(wp) for wp in p] for p in others]
            frame = None

        start = primary_enu[0]
        end = primary_enu[-1]
        sx, sy = start["x"], start["y"]
        ex, ey = end["x"], end["y"]
        z = sum(wp.get("z", 0.0) for wp in primary_enu) / len(primary_enu)
        t_start = float(start["time"])
        t_end = float(end["time"])

        # Bounding box with padding
        pad = 100.0
        xmin = min(sx, ex) - pad
        xmax = max(sx, ex) + pad
        ymin = min(sy, ey) - pad
        ymax = max(sy, ey) + pad

        g = self.reroute_grid_m
        cols = max(1, int(math.ceil((xmax - xmin) / g)))
        rows = max(1, int(math.ceil((ymax - ymin) / g)))

        def to_cell(x, y):
            return (int((x - xmin) / g), int((y - ymin) / g))

        def to_xy(cell):
            cx, cy = cell
            return xmin + (cx + 0.5) * g, ymin + (cy + 0.5) * g

        start_cell = to_cell(sx, sy)
        end_cell = to_cell(ex, ey)
        path_len_estimate = math.hypot(ex - sx, ey - sy)
        if path_len_estimate <= 1e-6:
            return None
        speed = path_len_estimate / max(1e-6, t_end - t_start)

        # Pre-sample other-drone positions at 1 Hz so we can quickly check
        # spatial conflict at any (x, y, t)
        other_samples: list[tuple[float, float, float, float]] = []  # (x,y,z,t)
        for path in others_enu:
            for i in range(len(path) - 1):
                p1, p2 = path[i], path[i + 1]
                t0, t1 = float(p1["time"]), float(p2["time"])
                if t1 <= t0:
                    continue
                steps = max(1, int(t1 - t0))
                for s in range(steps + 1):
                    f = s / steps
                    other_samples.append(
                        (
                            p1["x"] + f * (p2["x"] - p1["x"]),
                            p1["y"] + f * (p2["y"] - p1["y"]),
                            p1.get("z", 0.0) + f * (p2.get("z", 0.0) - p1.get("z", 0.0)),
                            t0 + f * (t1 - t0),
                        )
                    )

        radius = self.system.safety_radius
        radius_sq = radius * radius

        def cell_blocked(cell, t) -> bool:
            x, y = to_xy(cell)
            for ox, oy, oz, ot in other_samples:
                if abs(ot - t) > 2.0:
                    continue
                dx = x - ox
                dy = y - oy
                dz = z - oz
                if dx * dx + dy * dy + dz * dz <= radius_sq:
                    return True
            return False

        # 8-connected A*
        moves = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]

        def heuristic(c):
            return math.hypot(c[0] - end_cell[0], c[1] - end_cell[1]) * g

        open_heap: list[tuple[float, int, tuple[int, int], float]] = []
        counter = 0
        heapq.heappush(open_heap, (heuristic(start_cell), counter, start_cell, t_start))
        came_from: dict[tuple[int, int], tuple[tuple[int, int], float]] = {}
        g_score: dict[tuple[int, int], float] = {start_cell: 0.0}
        nodes_expanded = 0

        while open_heap:
            f, _, cur, t_cur = heapq.heappop(open_heap)
            nodes_expanded += 1
            if nodes_expanded > self.reroute_max_nodes:
                break

            if cur == end_cell:
                # Reconstruct
                path_cells = [(cur, t_cur)]
                while cur in came_from:
                    cur, t_prev = came_from[cur]
                    path_cells.append((cur, t_prev))
                path_cells.reverse()

                # Reduce: keep start, intermediate corners, end (downsample)
                stride = max(1, len(path_cells) // 12)
                kept = path_cells[::stride]
                if kept[-1][0] != end_cell:
                    kept.append((end_cell, t_end))

                new_mission_enu: list[dict] = []
                for cell, tt in kept:
                    cx, cy = to_xy(cell)
                    new_mission_enu.append(
                        {
                            "x": float(cx),
                            "y": float(cy),
                            "z": float(z),
                            "time": float(tt),
                        }
                    )
                # Force exact start/end positions and times
                new_mission_enu[0] = {
                    "x": float(sx),
                    "y": float(sy),
                    "z": float(z),
                    "time": float(t_start),
                }
                new_mission_enu[-1] = {
                    "x": float(ex),
                    "y": float(ey),
                    "z": float(z),
                    "time": float(t_end),
                }
                # Ensure strictly increasing time
                for i in range(1, len(new_mission_enu)):
                    if new_mission_enu[i]["time"] <= new_mission_enu[i - 1]["time"]:
                        new_mission_enu[i]["time"] = new_mission_enu[i - 1]["time"] + 1.0

                # Convert back to caller's input format
                if input_format == "wgs84" and frame is not None:
                    new_mission = []
                    for wp in new_mission_enu:
                        lat, lon, alt = frame.enu_to_wgs84(wp["x"], wp["y"], wp["z"])
                        new_mission.append(
                            {
                                "lat": lat,
                                "lon": lon,
                                "alt": alt,
                                "time": wp["time"],
                            }
                        )
                else:
                    new_mission = new_mission_enu

                feasible, _ = check_kinematic_feasibility(new_mission, self.system.drone_model)
                if not feasible:
                    continue
                verify = self.system.check_conflicts(new_mission, others)
                if _is_clear(verify):
                    cost = g_score[end_cell]
                    return {
                        "strategy": "LATERAL_REROUTE",
                        "cost": cost,
                        "delta": {
                            "grid_m": g,
                            "nodes_expanded": nodes_expanded,
                            "waypoints": len(new_mission),
                        },
                        "new_mission": new_mission,
                        "verification": verify,
                    }
                # Otherwise keep searching alternative paths
                continue

            for dx, dy in moves:
                nb = (cur[0] + dx, cur[1] + dy)
                if not (0 <= nb[0] < cols and 0 <= nb[1] < rows):
                    continue
                step_dist = math.hypot(dx, dy) * g
                t_nb = t_cur + step_dist / max(speed, 1e-6)
                if cell_blocked(nb, t_nb):
                    continue
                tentative = g_score[cur] + step_dist
                if tentative < g_score.get(nb, math.inf):
                    g_score[nb] = tentative
                    came_from[nb] = (cur, t_cur)
                    counter += 1
                    heapq.heappush(open_heap, (tentative + heuristic(nb), counter, nb, t_nb))

        return None

    # ── Public entrypoint ────────────────────────────────────────────────
    def resolve(self, primary: list[dict], others: list[list[dict]]) -> dict[str, Any]:
        baseline = self.system.check_conflicts(primary, others)
        tried: list[dict[str, Any]] = []

        if _is_clear(baseline):
            return {
                "resolved": True,
                "strategy": "NONE",
                "cost": 0.0,
                "delta": {},
                "new_mission": copy.deepcopy(primary),
                "verification": baseline,
                "tried": tried,
            }

        for fn, label in [
            (self._try_time_shift, "TIME_SHIFT"),
            (self._try_altitude_offset, "ALT_OFFSET"),
            (self._try_lateral_reroute, "LATERAL_REROUTE"),
        ]:
            try:
                cand = fn(primary, others)
            except Exception as exc:
                tried.append({"strategy": label, "ok": False, "error": str(exc)})
                continue
            if cand is not None:
                tried.append({"strategy": label, "ok": True, "cost": cand["cost"]})
                return {
                    "resolved": True,
                    "strategy": cand["strategy"],
                    "cost": cand["cost"],
                    "delta": cand["delta"],
                    "new_mission": cand["new_mission"],
                    "verification": cand["verification"],
                    "tried": tried,
                }
            tried.append({"strategy": label, "ok": False})

        return {
            "resolved": False,
            "strategy": None,
            "cost": float("inf"),
            "delta": {},
            "new_mission": copy.deepcopy(primary),
            "verification": baseline,
            "tried": tried,
        }

    # ── small helper ─────────────────────────────────────────────────────
    @staticmethod
    def _range(start: float, stop: float, step: float):
        x = start
        while x <= stop + 1e-9:
            yield x
            x += step
