# UAV Strategic Deconfliction System

[![CI](https://github.com/your-handle/UAV_deconfliction_system/actions/workflows/ci.yml/badge.svg)](.github/workflows/ci.yml)
[![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue.svg)](https://www.python.org/)
[![License: MIT](https://img.shields.io/badge/license-MIT-green.svg)](LICENSE)

Research-grade, production-shaped deconfliction service for unmanned
aircraft. Replaces classroom-style sample-based detection with closed-form
continuous collision detection, R-tree spatial-temporal indexing,
probabilistic conflict modelling, kinematic feasibility, polygonal
no-fly-zone enforcement, real ArduPilot/PX4 MAVLink log replay, and a
three-tier strategic resolver — wrapped in a FastAPI service with a
PostGIS-backed mission store and a live operator UI.

## Highlights

- **Closed-form CCD** — analytic quadratic root-finding on relative
  trajectories. Catches the high-speed crossings sample-based detectors
  miss.
- **R-tree pruning** — 4-D AABBs (x, y, z, t) take pair generation from
  O(N·M) toward O((N+M)·log N).
- **Probabilistic conflict** — 3-D Gaussian whose σ grows with look-ahead.
  Returns P(conflict) per encounter, not just a boolean.
- **Kinematic feasibility** — enforces max speed, climb/descent, turn
  rate against a `DroneModel`. Rejects plans real airframes can't fly.
- **WGS84 / ENU geodesy** — accept GPS lat/lon/alt (pyproj-backed,
  pure-Python fallback); engine math runs in metric ENU.
- **Geofence + altitude bands** — load any GeoJSON FeatureCollection;
  CRITICAL severity flips status, WARN/INFO surface without blocking.
- **MAVLink replay** — `.tlog`, `.bin`, `.log` from any modern autopilot
  toolchain. Synthetic encoder lets CI run end-to-end.
- **Strategic resolver** — TIME_SHIFT → ALT_OFFSET → A\* lateral reroute
  on a 4-D ENU grid. Verifies every candidate before returning.
- **FastAPI + WebSocket** — `/deconflict`, `/resolve`, mission CRUD,
  `/ws/telemetry` for tactical streaming.
- **Live UI** — Leaflet operator panel with mission builder, conflict
  overlay, geofence rendering, resolution preview.
- **PostGIS persistence** — `ST_MakeEnvelope` bbox column with GiST
  index; SQLite fallback when there's no Postgres.
- **PX4 SITL bridge** — pump live MAVLink telemetry into the engine at
  1 Hz, no autopilot required (works with simulated SITL too).

## Architecture

```text
web/index.html ──► api.py ──► resolver ──► conflict_checker ──► geo / geofence
                      │                                              │
                      ├──► storage.py (PostGIS / SQLite)              │
                      └──► WS /ws/telemetry ◄── px4_sitl_bridge ◄── MAVLink
                                              ◄── mavlink_replay  ◄── .tlog/.bin
```

## Quickstart

```bash
git clone <this repo>
cd UAV_deconfliction_system
pip install -e ".[dev,postgres]"

# Built-in scenario
python main.py --scenario 1

# Real-format MAVLink log + real-airspace GeoJSON
python main.py \
  --mavlink-log data/sample_flight_delhi.tlog \
  --no-fly-zones data/no_fly_zones_delhi.geojson

# Run the API + UI
uvicorn api:app --reload
# → http://127.0.0.1:8000/docs  (OpenAPI)
# → http://127.0.0.1:8000/ui/   (Leaflet operator UI)

# Or with PostGIS:
docker compose up
```

## API at a glance

| Method | Path             | Purpose                                    |
|--------|------------------|--------------------------------------------|
| GET    | `/`              | meta                                       |
| GET    | `/healthz`       | liveness                                   |
| GET    | `/version`       | dependency report                          |
| POST   | `/deconflict`    | strategic deconfliction (and optional fix) |
| POST   | `/resolve`       | always run resolver                        |
| POST   | `/missions`      | persist a mission                          |
| GET    | `/missions[/id]` | list / fetch                               |
| DELETE | `/missions/{id}` | delete                                     |
| WS     | `/ws/telemetry`  | tactical streaming loop                    |

## Project layout

```text
conflict_checker.py     CCD + R-tree + probability + kinematic
geo.py                  WGS84 ↔ ENU (pyproj + fallback)
geofence.py             GeoJSON polygon + altitude band intersection
mavlink_replay.py       .tlog/.bin parser + synthetic encoder
resolver.py             time-shift → altitude → A* reroute
api.py                  FastAPI + WebSocket + static UI mount
storage.py              PostGIS / SQLite mission store
px4_sitl_bridge.py      Live MAVLink telemetry pump
web/index.html          Leaflet operator UI
data/                   Sample MAVLink log + sample no-fly-zones
docs/                   mkdocs site (architecture, algorithms, API)
tests/                  60+ tests across every layer
.github/workflows/      CI (pytest + ruff + mypy + Docker) + Docs deploy
Dockerfile              Production image
docker-compose.yml      API + PostGIS stack
pyproject.toml          Build + lint + type config
```

## Tests

```bash
pytest -v
```

60+ tests including a Hypothesis property test that proves CCD ≡
dense-sampling outside the boundary-ambiguity zone (the place where
sampling demonstrably fails — and the entire reason for CCD).

## Documentation

`mkdocs serve` → <http://localhost:8000>

Pages: Home · Getting Started · Architecture · CCD · Probabilistic
Conflict · Resolver · API Reference · MAVLink · Geofence · Deployment.

Auto-deployed to GitHub Pages on push to `main`.

## License

MIT.
