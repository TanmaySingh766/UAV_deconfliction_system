# UAV Strategic Deconfliction System

A research-grade, production-shaped deconfliction service for unmanned aircraft.

The engine takes a primary mission and any number of other-drone trajectories
and answers two questions:

1. **Will it conflict?** — closed-form continuous collision detection,
   R-tree spatial-temporal pruning, probabilistic uncertainty, kinematic
   feasibility, and polygonal no-fly-zone enforcement.
2. **If yes, what's the cheapest fix?** — three-tier resolver:
   time shift → altitude band offset → A\* lateral reroute on a 4-D grid.

## At a glance

| Capability                           | Module                            |
|--------------------------------------|-----------------------------------|
| Closed-form CCD                      | `conflict_checker.py`             |
| R-tree 4-D pruning                   | `conflict_checker.py`             |
| Probabilistic conflict (Gaussian)    | `conflict_checker.py`             |
| WGS84 ↔ ENU geodesy                  | `geo.py`                          |
| Geofence + altitude bands            | `geofence.py`                     |
| ArduPilot/PX4 log replay             | `mavlink_replay.py`               |
| Synthetic `.tlog` generator          | `mavlink_replay.py`               |
| Strategic resolver                   | `resolver.py`                     |
| FastAPI + WebSocket service          | `api.py`                          |
| PostgreSQL + PostGIS persistence     | `storage.py`                      |
| PX4 SITL telemetry bridge            | `px4_sitl_bridge.py`              |
| Live operator UI (Leaflet)           | `web/index.html`                  |

## Why does this exist?

Most "drone path checkers" do dense temporal sampling against a tabular
database of waypoints. That works in a classroom and fails the moment two
drones cross at high closing speeds — the algorithm's blindspot is exactly
where harm happens.

This project replaces sampling with analytic solutions, encodes uncertainty
explicitly, integrates with the actual MAVLink ecosystem instead of toy
data, and provides a *proposed-fix* layer so an operator gets actionable
output instead of just a red light.

## Two-minute tour

```bash
pip install -e ".[dev,postgres]"

# Run a built-in conflict scenario
python main.py --scenario 1

# Replay a real MAVLink log against a real-airspace GeoJSON
python main.py \
    --mavlink-log data/sample_flight_delhi.tlog \
    --no-fly-zones data/no_fly_zones_delhi.geojson

# Spin up the API + UI
uvicorn api:app --reload
# open http://127.0.0.1:8000/ui/
```

See [Getting Started](getting-started.md) for the full walkthrough.
