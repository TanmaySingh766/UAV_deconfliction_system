# Architecture

## Layer cake

```
┌──────────────────────────────────────────────────────────────────────┐
│  web/index.html  (Leaflet)                                            │
│      ↓ HTTP / WebSocket                                              │
│  api.py  (FastAPI)                                                    │
│      ├─ POST /deconflict   (strategic, batch)                        │
│      ├─ POST /resolve      (strategic + fix)                         │
│      ├─ POST /missions     (CRUD, persisted)                         │
│      └─ WS   /ws/telemetry (tactical, streaming)                     │
│      ↓                                                                │
│  resolver.py     ──► conflict_checker.py ──► geo.py / geofence.py    │
│      ↓                                                                │
│  storage.py  (PostGIS or SQLite)                                      │
│                                                                       │
│  px4_sitl_bridge.py  ◄── MAVLink ◄── PX4/ArduPilot SITL or real FCU  │
│  mavlink_replay.py   ◄── .tlog / .bin                                │
└──────────────────────────────────────────────────────────────────────┘
```

## Module responsibilities

| Module                  | Responsibility                                                            |
|-------------------------|---------------------------------------------------------------------------|
| `conflict_checker.py`   | Core engine — closed-form CCD, R-tree, probability, kinematic feasibility |
| `geo.py`                | WGS84 ↔ ECEF ↔ ENU. pyproj-backed, pure-Python fallback                   |
| `geofence.py`           | GeoJSON loader, segment-vs-polygon intersection with altitude bands       |
| `mavlink_replay.py`     | Parse + generate MAVLink2 `.tlog`/`.bin`/`.log` files                     |
| `resolver.py`           | 3-tier ladder: time-shift → altitude → A\* lateral reroute                |
| `api.py`                | FastAPI service — REST + WebSocket, mounts `/ui` static                   |
| `storage.py`            | Mission persistence — PostGIS preferred, SQLite fallback                  |
| `px4_sitl_bridge.py`    | Live MAVLink ingestion → rolling window → tactical deconfliction          |
| `web/index.html`        | Leaflet operator UI (mission builder, conflicts, geofence, resolution)    |

## Data contract

A **waypoint** is a dict in either format — the engine sniffs and converts:

```python
# Local ENU metres (already in a flat frame)
{"x": 0.0, "y": 0.0, "z": 5.0, "time": 0.0}

# WGS84 (real GPS — ArduPilot/PX4/Remote ID native)
{"lat": 28.6139, "lon": 77.2090, "alt": 100.0, "time": 0.0}
```

A **mission** is `List[Waypoint]`. A **scenario** is one primary mission plus
`List[List[Waypoint]]` of other-drone missions.

## Flow: a single `check_conflicts` call

1. **Format detection** — `geo.detect_format(primary)` → `"wgs84"` or `"enu"`.
2. **Projection** (if WGS84) — `geo.convert_missions_to_enu(...)` anchors a
   `GeoFrame` at the primary's first waypoint and projects everything to
   metric ENU.
3. **Kinematic feasibility** — `check_kinematic_feasibility(primary, model)`.
4. **Segmentation** — every consecutive pair of waypoints becomes a
   `Segment` with constant velocity and a 4-D AABB.
5. **R-tree pruning** — primary segments query an R-tree of other-drone
   segment AABBs (padded by safety radius and time tolerance).
6. **Closed-form CCD** — for each candidate pair, `_segment_ccd` solves
   $\|p_a(t) - p_b(t)\|^2 = r^2$ analytically in the overlapping time
   window.
7. **Probabilistic gate** — Gaussian growing with $\sigma(\Delta t)$ gives
   `P(conflict)` per encounter.
8. **Geofence** — segment vs every loaded polygon, gated by altitude band.
9. **Severity assembly** — CRITICAL geofence breaches flip status; deduped
   conflicts come back with `t_enter`, `t_exit`, `min_distance`,
   `probability`, optional `location_wgs84`.
10. **Result envelope** — status, conflicts, geofence violations, summary,
    feasibility, geo_frame.

## Flow: `Resolver.resolve`

Tries the cheapest fix first; the first one that returns `"clear"` AND is
kinematically feasible wins.

1. **TIME_SHIFT** — Δt sweep over `[step, max_shift]` in both directions.
2. **ALT_OFFSET** — Δz sweep up/down (UTM-style band separation).
3. **LATERAL_REROUTE** — A\* on a 4-D ENU grid, blocked cells are anywhere
   within safety radius of any other-drone segment at the matching time
   (and any geofence polygon).
