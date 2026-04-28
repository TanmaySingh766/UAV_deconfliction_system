"""
geo.py
──────
WGS84 ↔ local ENU (East-North-Up) coordinate conversion for UAV missions.

Why this exists
───────────────
GPS receivers, MAVLink, ArduPilot, PX4, DJI SDKs, ADS-B and Remote ID all
emit positions in WGS84 (latitude, longitude, altitude). WGS84 angles are
not directly usable for distance math — 1° of latitude is ~111 km, but 1° of
longitude is ~111 km at the equator, ~78 km at Delhi (28° N), and 0 km at
the poles.

The standard fix is to pick a local reference (the takeoff point or mission
centroid), then project every point into a flat metric **East-North-Up**
frame anchored at that reference. Inside ENU we get clean Pythagoras and
everything in the existing CCD engine just works.

Public API
──────────
    GeoFrame(ref_lat, ref_lon, ref_alt)
        .wgs84_to_enu(lat, lon, alt) -> (e, n, u)
        .enu_to_wgs84(e, n, u)       -> (lat, lon, alt)

    convert_mission_to_enu(mission, frame=None) -> (mission_enu, frame)
        Accepts a mission whose waypoints contain EITHER {x, y, z, time}
        (already-local) or {lat, lon, alt, time} (GPS). Returns the
        canonical {x, y, z, time} form plus the GeoFrame used.

    detect_format(mission) -> "enu" | "wgs84"

Implementation notes
────────────────────
We use pyproj when available — it ships the official IGN/EPSG transforms
and is what aviation toolchains use. If pyproj is missing we fall back to
a pure-math WGS84 ellipsoid model so the package still installs on bare
Python. The fallback is accurate to <1 m for ranges under ~50 km from the
reference point, which covers any realistic single-flight envelope.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

try:
    from pyproj import Transformer

    _HAS_PYPROJ = True
except ImportError:
    _HAS_PYPROJ = False


# WGS84 ellipsoid constants
_WGS84_A = 6378137.0  # semi-major axis (m)
_WGS84_F = 1.0 / 298.257223563  # flattening
_WGS84_B = _WGS84_A * (1.0 - _WGS84_F)  # semi-minor axis
_WGS84_E2 = 1.0 - (_WGS84_B * _WGS84_B) / (_WGS84_A * _WGS84_A)


def _wgs84_to_ecef(lat_deg: float, lon_deg: float, alt_m: float) -> tuple[float, float, float]:
    """Geodetic (lat, lon, alt) → Earth-Centered-Earth-Fixed (X, Y, Z) in metres."""
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    sin_lat = math.sin(lat)
    cos_lat = math.cos(lat)
    n = _WGS84_A / math.sqrt(1.0 - _WGS84_E2 * sin_lat * sin_lat)
    x = (n + alt_m) * cos_lat * math.cos(lon)
    y = (n + alt_m) * cos_lat * math.sin(lon)
    z = (n * (1.0 - _WGS84_E2) + alt_m) * sin_lat
    return x, y, z


def _ecef_to_wgs84(x: float, y: float, z: float) -> tuple[float, float, float]:
    """Inverse of _wgs84_to_ecef — closed-form Bowring iteration."""
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    if p < 1e-9:
        # On the polar axis
        lat = math.copysign(math.pi / 2.0, z)
        alt = abs(z) - _WGS84_B
        return math.degrees(lat), math.degrees(lon), alt

    # Initial guess
    lat = math.atan2(z, p * (1.0 - _WGS84_E2))
    for _ in range(6):
        sin_lat = math.sin(lat)
        n = _WGS84_A / math.sqrt(1.0 - _WGS84_E2 * sin_lat * sin_lat)
        alt = p / math.cos(lat) - n
        lat = math.atan2(z, p * (1.0 - _WGS84_E2 * n / (n + alt)))
    sin_lat = math.sin(lat)
    n = _WGS84_A / math.sqrt(1.0 - _WGS84_E2 * sin_lat * sin_lat)
    alt = p / math.cos(lat) - n
    return math.degrees(lat), math.degrees(lon), alt


# ──────────────────────────────────────────────────────────────────────────
#  GeoFrame — local ENU anchored at a reference WGS84 point
# ──────────────────────────────────────────────────────────────────────────
@dataclass
class GeoFrame:
    ref_lat: float
    ref_lon: float
    ref_alt: float = 0.0

    def __post_init__(self):
        # Pre-compute the rotation matrix (ECEF → ENU at reference)
        lat = math.radians(self.ref_lat)
        lon = math.radians(self.ref_lon)
        self._sin_lat = math.sin(lat)
        self._cos_lat = math.cos(lat)
        self._sin_lon = math.sin(lon)
        self._cos_lon = math.cos(lon)
        self._ref_ecef = _wgs84_to_ecef(self.ref_lat, self.ref_lon, self.ref_alt)

        if _HAS_PYPROJ:
            # pyproj does the same thing internally but is well-tested. We use
            # the standard EPSG:4979 (WGS84 3D) → ECEF (EPSG:4978) transform.
            self._to_ecef = Transformer.from_crs("EPSG:4979", "EPSG:4978", always_xy=True)
            self._from_ecef = Transformer.from_crs("EPSG:4978", "EPSG:4979", always_xy=True)
        else:
            self._to_ecef = None
            self._from_ecef = None

    def wgs84_to_enu(self, lat: float, lon: float, alt: float) -> tuple[float, float, float]:
        """Convert geodetic coordinates to local ENU metres."""
        if self._to_ecef is not None:
            x, y, z = self._to_ecef.transform(lon, lat, alt)
        else:
            x, y, z = _wgs84_to_ecef(lat, lon, alt)

        dx = x - self._ref_ecef[0]
        dy = y - self._ref_ecef[1]
        dz = z - self._ref_ecef[2]

        e = -self._sin_lon * dx + self._cos_lon * dy
        n = (
            -self._sin_lat * self._cos_lon * dx
            - self._sin_lat * self._sin_lon * dy
            + self._cos_lat * dz
        )
        u = (
            self._cos_lat * self._cos_lon * dx
            + self._cos_lat * self._sin_lon * dy
            + self._sin_lat * dz
        )
        return e, n, u

    def enu_to_wgs84(self, e: float, n: float, u: float) -> tuple[float, float, float]:
        """Inverse: local ENU metres back to WGS84 lat/lon/alt."""
        dx = (
            -self._sin_lon * e
            - self._sin_lat * self._cos_lon * n
            + self._cos_lat * self._cos_lon * u
        )
        dy = (
            self._cos_lon * e
            - self._sin_lat * self._sin_lon * n
            + self._cos_lat * self._sin_lon * u
        )
        dz = self._cos_lat * n + self._sin_lat * u

        x = self._ref_ecef[0] + dx
        y = self._ref_ecef[1] + dy
        z = self._ref_ecef[2] + dz

        if self._from_ecef is not None:
            lon, lat, alt = self._from_ecef.transform(x, y, z)
            return lat, lon, alt
        return _ecef_to_wgs84(x, y, z)


# ──────────────────────────────────────────────────────────────────────────
#  Mission helpers
# ──────────────────────────────────────────────────────────────────────────
def detect_format(mission: list[dict]) -> str:
    """Return 'wgs84' if waypoints carry lat/lon, otherwise 'enu'."""
    if not mission:
        return "enu"
    first = mission[0]
    if "lat" in first and "lon" in first:
        return "wgs84"
    return "enu"


def convert_mission_to_enu(
    mission: list[dict], frame: GeoFrame | None = None
) -> tuple[list[dict], GeoFrame]:
    """
    Accept a mission in either format and return canonical {x,y,z,time}
    waypoints plus the GeoFrame used.

    If the mission is already ENU, a pass-through copy is returned and the
    supplied frame (or a default one anchored at 0,0) is echoed back.
    """
    if not mission:
        return [], frame or GeoFrame(0.0, 0.0, 0.0)

    if detect_format(mission) == "enu":
        out = [dict(wp) for wp in mission]
        return out, frame or GeoFrame(0.0, 0.0, 0.0)

    # WGS84 input — anchor frame at the first waypoint if none given
    if frame is None:
        f = mission[0]
        frame = GeoFrame(float(f["lat"]), float(f["lon"]), float(f.get("alt", 0.0)))

    out: list[dict] = []
    for wp in mission:
        e, n, u = frame.wgs84_to_enu(float(wp["lat"]), float(wp["lon"]), float(wp.get("alt", 0.0)))
        out.append(
            {
                "x": e,
                "y": n,
                "z": u,
                "time": float(wp["time"]),
            }
        )
    return out, frame


def convert_missions_to_enu(
    primary: list[dict], others: list[list[dict]]
) -> tuple[list[dict], list[list[dict]], GeoFrame]:
    """
    Convert a primary mission and all other-drone missions to a shared ENU
    frame. The frame is anchored at the primary's first waypoint when the
    primary is in WGS84; otherwise we keep ENU as-is (frame at 0,0,0).
    """
    primary_enu, frame = convert_mission_to_enu(primary)
    others_enu = [convert_mission_to_enu(o, frame=frame)[0] for o in others]
    return primary_enu, others_enu, frame
