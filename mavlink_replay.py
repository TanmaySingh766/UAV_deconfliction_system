"""
mavlink_replay.py
─────────────────
Replay real (or simulated) drone flight logs into the deconfliction engine.

What this does
──────────────
Parses telemetry / flight logs in the formats actually produced by the
ArduPilot, PX4, MAVProxy and QGroundControl ecosystem:

    .tlog   — MAVProxy telemetry log    (raw MAVLink stream, ground-side)
    .bin    — ArduPilot DataFlash log   (on-board, parsed via pymavlink)
    .log    — ArduPilot text log        (legacy, pre-DataFlash)

For each log, we extract the position-stream messages and reduce them to
the canonical waypoint format used everywhere else in this project:

    [{"lat": float, "lon": float, "alt": float, "time": float}, …]

We sample at a chosen interval (default 1 Hz) and clip to a max number of
waypoints — real logs can carry tens of thousands of GLOBAL_POSITION_INT
samples and the deconfliction engine doesn't need that density.

Synthetic logs
──────────────
generate_synthetic_tlog(...) produces a real-format .tlog using
pymavlink's MAVLink2 encoder. This lets the test suite, CI, and the
README demo run end-to-end without anyone having to ship binary logs.

Public API
──────────
    load_mavlink_log(path, sample_hz=1.0, max_waypoints=500) -> List[Dict]
    generate_synthetic_tlog(out_path, waypoints, system_id=1) -> Path

Notes
─────
- We prefer the MAVLink GLOBAL_POSITION_INT message (lat/lon/alt in
  WGS84 + relative_alt + heading + velocity). It's the standard for
  position telemetry on every modern autopilot.
- For .bin logs we fall back to GPS, POS, or AHR2 records depending on
  what's present in the file.
- All times are normalised to seconds-since-mission-start, which is
  what conflict_checker expects.
"""

from __future__ import annotations

import math
import struct
from pathlib import Path

try:
    from pymavlink import mavutil
    from pymavlink.dialects.v20 import common as mavlink2

    _HAS_PYMAVLINK = True
except ImportError:
    _HAS_PYMAVLINK = False


# Messages we know how to extract (in priority order)
_POS_MSGS_TLOG = ("GLOBAL_POSITION_INT", "GPS_RAW_INT")
_POS_MSGS_BIN = ("GPS", "POS", "AHR2", "GLOBAL_POSITION_INT")


# ──────────────────────────────────────────────────────────────────────────
#  Loader
# ──────────────────────────────────────────────────────────────────────────
def load_mavlink_log(path: str, sample_hz: float = 1.0, max_waypoints: int = 500) -> list[dict]:
    """
    Parse a MAVLink log file and return canonical WGS84 waypoints.

    sample_hz limits how densely we keep samples (1.0 = one per second).
    max_waypoints clips the result so we don't choke the CCD engine.
    """
    if not _HAS_PYMAVLINK:
        raise ImportError(
            "pymavlink is required for MAVLink log replay. Install with: pip install pymavlink"
        )

    p = Path(path)
    if not p.exists():
        raise FileNotFoundError(f"log file not found: {path}")

    suffix = p.suffix.lower()
    if suffix in (".tlog", ".log"):
        msg_types = _POS_MSGS_TLOG
    elif suffix == ".bin":
        msg_types = _POS_MSGS_BIN
    else:
        # Try anyway — pymavlink can usually figure it out.
        msg_types = _POS_MSGS_TLOG + _POS_MSGS_BIN

    mlog = mavutil.mavlink_connection(str(p), robust_parsing=True)

    raw: list[dict] = []
    try:
        while True:
            msg = mlog.recv_match(type=list(msg_types), blocking=False)
            if msg is None:
                break
            d = _msg_to_waypoint(msg)
            if d is not None:
                raw.append(d)
    finally:
        # pymavlink keeps the underlying file handle open; on Windows the
        # tempdir-based tests can't delete the file while it's mapped.
        try:
            mlog.close()
        except Exception:
            pass

    if not raw:
        return []

    # Normalise time to seconds-since-start
    t0 = raw[0]["time"]
    for wp in raw:
        wp["time"] = wp["time"] - t0

    # Down-sample by sample_hz
    period = 1.0 / max(sample_hz, 1e-3)
    sampled: list[dict] = []
    last_t = -math.inf
    for wp in raw:
        if wp["time"] - last_t >= period:
            sampled.append(wp)
            last_t = wp["time"]

    # Clip to max_waypoints (uniformly)
    if len(sampled) > max_waypoints:
        step = len(sampled) / max_waypoints
        sampled = [sampled[int(i * step)] for i in range(max_waypoints)]

    return sampled


def _msg_to_waypoint(msg) -> dict | None:
    """Convert a single MAVLink message into a {lat,lon,alt,time} dict."""
    name = msg.get_type()

    # GLOBAL_POSITION_INT: lat/lon in 1e-7 deg, alt in mm
    if name == "GLOBAL_POSITION_INT":
        lat = msg.lat * 1e-7
        lon = msg.lon * 1e-7
        alt = msg.alt * 1e-3  # mm → m, MSL
        # time_boot_ms is monotonic milliseconds since FCU boot
        t = msg.time_boot_ms / 1000.0
        if abs(lat) < 1e-3 and abs(lon) < 1e-3:
            return None  # GPS not yet locked
        return {"lat": lat, "lon": lon, "alt": alt, "time": t}

    # GPS_RAW_INT: same units, slightly different field set
    if name == "GPS_RAW_INT":
        if getattr(msg, "fix_type", 0) < 2:
            return None
        lat = msg.lat * 1e-7
        lon = msg.lon * 1e-7
        alt = msg.alt * 1e-3
        t = msg.time_usec / 1e6
        return {"lat": lat, "lon": lon, "alt": alt, "time": t}

    # ArduPilot DataFlash GPS message
    if name == "GPS":
        lat = getattr(msg, "Lat", 0.0)
        lon = getattr(msg, "Lng", 0.0)
        alt = getattr(msg, "Alt", 0.0)
        t = getattr(msg, "TimeUS", 0) / 1e6
        if abs(lat) < 1e-3 and abs(lon) < 1e-3:
            return None
        return {"lat": float(lat), "lon": float(lon), "alt": float(alt), "time": float(t)}

    # ArduPilot DataFlash POS / AHR2 (estimator output, fewer dropouts)
    if name in ("POS", "AHR2"):
        lat = getattr(msg, "Lat", 0.0)
        lon = getattr(msg, "Lng", 0.0)
        alt = getattr(msg, "Alt", 0.0)
        t = getattr(msg, "TimeUS", 0) / 1e6
        if abs(lat) < 1e-3 and abs(lon) < 1e-3:
            return None
        return {"lat": float(lat), "lon": float(lon), "alt": float(alt), "time": float(t)}

    return None


# ──────────────────────────────────────────────────────────────────────────
#  Synthetic .tlog generator
# ──────────────────────────────────────────────────────────────────────────
def generate_synthetic_tlog(
    out_path: str, waypoints: list[dict], system_id: int = 1, component_id: int = 1
) -> Path:
    """
    Encode a list of WGS84 waypoints into a valid MAVProxy-format .tlog.

    A .tlog is a stream of records framed as:
        uint64 time_usec_be   ‖   raw MAVLink2 packet bytes

    Each waypoint becomes one GLOBAL_POSITION_INT message — the same one
    a real ArduCopter / PX4 vehicle emits at 5–10 Hz over MAVLink.
    """
    if not _HAS_PYMAVLINK:
        raise ImportError("pymavlink is required. pip install pymavlink")

    if not waypoints:
        raise ValueError("waypoints list is empty")

    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)

    mav = mavlink2.MAVLink(file=None, srcSystem=system_id, srcComponent=component_id)

    with p.open("wb") as f:
        for wp in waypoints:
            t_s = float(wp["time"])
            time_boot_ms = int(t_s * 1000)
            time_usec = int(t_s * 1_000_000)

            # GLOBAL_POSITION_INT field encoding
            lat = int(round(float(wp["lat"]) * 1e7))
            lon = int(round(float(wp["lon"]) * 1e7))
            alt_mm = int(round(float(wp.get("alt", 0.0)) * 1000))
            relative_alt_mm = alt_mm
            vx = vy = vz = 0
            hdg = 65535  # unknown

            msg = mavlink2.MAVLink_global_position_int_message(
                time_boot_ms=time_boot_ms,
                lat=lat,
                lon=lon,
                alt=alt_mm,
                relative_alt=relative_alt_mm,
                vx=vx,
                vy=vy,
                vz=vz,
                hdg=hdg,
            )
            packet = msg.pack(mav)

            # tlog framing: 8-byte big-endian microseconds, then packet bytes
            f.write(struct.pack(">Q", time_usec))
            f.write(packet)

    return p
