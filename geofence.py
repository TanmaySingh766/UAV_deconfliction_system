"""
geofence.py
───────────
No-fly zone (NFZ) / restricted airspace handling.

What this does
──────────────
Loads polygonal no-fly zones from a GeoJSON FeatureCollection (the format
used by DGCA AirSpace, FAA UAS Facility Maps, EASA Geo-Awareness, AirMap,
OpenAIP, etc.) and checks whether a mission's trajectory enters any zone.

Each zone may carry:
    - "geometry"      : Polygon or MultiPolygon (WGS84 lon/lat)
    - "properties":
        - "name"      : human-readable label (e.g. "IGI Airport CTR")
        - "min_alt_m" : floor in metres MSL (default: 0,    surface)
        - "max_alt_m" : ceiling in metres MSL (default: ∞,  unlimited)
        - "severity"  : one of "INFO" | "WARN" | "CRITICAL" (default WARN)
        - "kind"      : free-form ("airport", "military", "stadium", "tfr"…)

Algorithm
─────────
Trajectories are linearly interpolated between waypoints. Each segment is
turned into a 2D LineString (lon, lat) and intersected against every zone
polygon. When the segment also overlaps the zone's altitude band [min, max]
we flag it as a violation. Both intersection geometry and the affected time
window are returned so the resolver can plan around it.

Public API
──────────
    NoFlyZone(name, polygon, min_alt_m, max_alt_m, severity, kind)
    load_geojson_zones(path) -> List[NoFlyZone]
    check_geofence_violations(mission, zones, frame=None) -> List[Dict]
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

try:
    from shapely.geometry import LineString, Polygon, shape

    _HAS_SHAPELY = True
except ImportError:
    _HAS_SHAPELY = False

from geo import GeoFrame, detect_format


# ──────────────────────────────────────────────────────────────────────────
#  Data model
# ──────────────────────────────────────────────────────────────────────────
@dataclass
class NoFlyZone:
    name: str
    polygon: Any  # shapely Polygon or MultiPolygon
    min_alt_m: float = 0.0
    max_alt_m: float = float("inf")
    severity: str = "WARN"  # INFO | WARN | CRITICAL
    kind: str = "restricted"

    def altitude_overlaps(self, z0: float, z1: float) -> bool:
        lo = min(z0, z1)
        hi = max(z0, z1)
        return not (hi < self.min_alt_m or lo > self.max_alt_m)


# ──────────────────────────────────────────────────────────────────────────
#  GeoJSON loader
# ──────────────────────────────────────────────────────────────────────────
def load_geojson_zones(path: str) -> list[NoFlyZone]:
    """Load a list of NoFlyZone objects from a GeoJSON FeatureCollection."""
    if not _HAS_SHAPELY:
        raise ImportError(
            "shapely is required for geofence support. Install with: pip install shapely"
        )

    p = Path(path)
    if not p.exists():
        raise FileNotFoundError(f"GeoJSON not found: {path}")

    with p.open("r", encoding="utf-8") as f:
        data = json.load(f)

    features = data.get("features", []) if data.get("type") == "FeatureCollection" else [data]

    zones: list[NoFlyZone] = []
    for feat in features:
        geom = feat.get("geometry")
        if not geom or geom.get("type") not in ("Polygon", "MultiPolygon"):
            continue
        poly = shape(geom)
        props = feat.get("properties") or {}
        zones.append(
            NoFlyZone(
                name=str(props.get("name", "unnamed")),
                polygon=poly,
                min_alt_m=float(props.get("min_alt_m", 0.0)),
                max_alt_m=float(props.get("max_alt_m", float("inf"))),
                severity=str(props.get("severity", "WARN")).upper(),
                kind=str(props.get("kind", "restricted")),
            )
        )
    return zones


# ──────────────────────────────────────────────────────────────────────────
#  Mission → list of (lon, lat, alt, time) waypoints
# ──────────────────────────────────────────────────────────────────────────
def _normalise_waypoints(
    mission: list[dict], frame: GeoFrame | None
) -> list[tuple[float, float, float, float]]:
    """Return [(lon, lat, alt, time), …] regardless of input format."""
    if not mission:
        return []
    fmt = detect_format(mission)
    if fmt == "wgs84":
        return [
            (float(wp["lon"]), float(wp["lat"]), float(wp.get("alt", 0.0)), float(wp["time"]))
            for wp in mission
        ]
    # ENU input → need a frame to recover lon/lat
    if frame is None:
        raise ValueError(
            "ENU mission given to geofence check without a GeoFrame — "
            "either pass WGS84 waypoints or supply the frame used to "
            "create the ENU coordinates."
        )
    out: list[tuple[float, float, float, float]] = []
    for wp in mission:
        lat, lon, alt = frame.enu_to_wgs84(float(wp["x"]), float(wp["y"]), float(wp.get("z", 0.0)))
        out.append((lon, lat, alt, float(wp["time"])))
    return out


# ──────────────────────────────────────────────────────────────────────────
#  Core: segment-vs-zone intersection
# ──────────────────────────────────────────────────────────────────────────
def check_geofence_violations(
    mission: list[dict], zones: list[NoFlyZone], frame: GeoFrame | None = None
) -> list[dict[str, Any]]:
    """
    Return a list of violations. Each violation is a dict with:
        - zone_name, zone_kind, severity
        - segment_index : which segment of the mission triggered it
        - t_enter, t_exit : interpolated time interval inside the zone
        - location : (lon, lat, alt) of entry point
        - exit_location : (lon, lat, alt) of exit point
    """
    if not _HAS_SHAPELY or not zones or not mission:
        return []

    wps = _normalise_waypoints(mission, frame)
    if len(wps) < 2:
        return []

    violations: list[dict[str, Any]] = []

    for i in range(len(wps) - 1):
        lon0, lat0, alt0, t0 = wps[i]
        lon1, lat1, alt1, t1 = wps[i + 1]
        if t1 <= t0:
            continue
        seg = LineString([(lon0, lat0), (lon1, lat1)])

        for zone in zones:
            if not zone.altitude_overlaps(alt0, alt1):
                continue
            inter = seg.intersection(zone.polygon)
            if inter.is_empty:
                continue

            # Find the parametric (lon,lat) range of the intersection along the
            # segment, then interpolate time + altitude at the entry/exit ends.
            try:
                if inter.geom_type == "Point":
                    coords = [(inter.x, inter.y)]
                elif inter.geom_type in ("LineString",):
                    coords = list(inter.coords)
                elif inter.geom_type == "MultiLineString":
                    coords = []
                    for part in inter.geoms:
                        coords.extend(part.coords)
                elif inter.geom_type == "GeometryCollection":
                    coords = []
                    for part in inter.geoms:
                        if hasattr(part, "coords"):
                            coords.extend(part.coords)
                else:
                    coords = list(getattr(inter, "coords", []))
            except Exception:
                coords = []

            if not coords:
                continue

            # parameter along the segment in [0, 1]
            seg_dx = lon1 - lon0
            seg_dy = lat1 - lat0
            seg_len_sq = seg_dx * seg_dx + seg_dy * seg_dy
            if seg_len_sq < 1e-18:
                continue

            params: list[float] = []
            for cx, cy in coords:
                t = ((cx - lon0) * seg_dx + (cy - lat0) * seg_dy) / seg_len_sq
                params.append(max(0.0, min(1.0, t)))
            p_enter = min(params)
            p_exit = max(params)

            t_enter = t0 + p_enter * (t1 - t0)
            t_exit = t0 + p_exit * (t1 - t0)
            alt_enter = alt0 + p_enter * (alt1 - alt0)
            alt_exit = alt0 + p_exit * (alt1 - alt0)
            lon_enter = lon0 + p_enter * (lon1 - lon0)
            lat_enter = lat0 + p_enter * (lat1 - lat0)
            lon_exit = lon0 + p_exit * (lon1 - lon0)
            lat_exit = lat0 + p_exit * (lat1 - lat0)

            violations.append(
                {
                    "zone_name": zone.name,
                    "zone_kind": zone.kind,
                    "severity": zone.severity,
                    "segment_index": i,
                    "t_enter": round(float(t_enter), 3),
                    "t_exit": round(float(t_exit), 3),
                    "location": {
                        "lat": round(lat_enter, 7),
                        "lon": round(lon_enter, 7),
                        "alt": round(alt_enter, 2),
                    },
                    "exit_location": {
                        "lat": round(lat_exit, 7),
                        "lon": round(lon_exit, 7),
                        "alt": round(alt_exit, 2),
                    },
                    "altitude_band": {
                        "min_alt_m": zone.min_alt_m,
                        "max_alt_m": (zone.max_alt_m if math.isfinite(zone.max_alt_m) else None),
                    },
                }
            )

    return violations


# ──────────────────────────────────────────────────────────────────────────
#  Convenience: build a circular zone (e.g. airport CTR) from a centre point
# ──────────────────────────────────────────────────────────────────────────
def circular_zone(
    name: str,
    centre_lat: float,
    centre_lon: float,
    radius_m: float,
    min_alt_m: float = 0.0,
    max_alt_m: float = float("inf"),
    severity: str = "CRITICAL",
    kind: str = "airport",
    segments: int = 64,
) -> NoFlyZone:
    """Create an approximately-circular polygon zone using equirectangular math."""
    if not _HAS_SHAPELY:
        raise ImportError("shapely is required. pip install shapely")
    deg_lat_per_m = 1.0 / 111_320.0
    deg_lon_per_m = 1.0 / (111_320.0 * math.cos(math.radians(centre_lat)))
    pts = []
    for k in range(segments):
        theta = 2.0 * math.pi * k / segments
        d_lat = radius_m * math.cos(theta) * deg_lat_per_m
        d_lon = radius_m * math.sin(theta) * deg_lon_per_m
        pts.append((centre_lon + d_lon, centre_lat + d_lat))
    pts.append(pts[0])
    return NoFlyZone(
        name=name,
        polygon=Polygon(pts),
        min_alt_m=min_alt_m,
        max_alt_m=max_alt_m,
        severity=severity,
        kind=kind,
    )
