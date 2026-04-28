# Getting Started

## Install

```bash
git clone https://github.com/your-handle/UAV_deconfliction_system.git
cd UAV_deconfliction_system
pip install -e ".[dev,postgres]"
```

The `dev` extra pulls in pytest, hypothesis, ruff, mypy, mkdocs-material,
httpx (for FastAPI testing). The `postgres` extra adds psycopg2 — skip it
if you only want the SQLite fallback.

System libraries you also need (one-shot):

=== "Ubuntu / Debian"
    ```bash
    sudo apt-get install libspatialindex-dev libgeos-dev proj-bin
    ```

=== "macOS (Homebrew)"
    ```bash
    brew install spatialindex geos proj
    ```

=== "Windows"
    The wheels on PyPI ship the binaries; nothing extra needed.

## First conflict check

```python
from conflict_checker import UAVDeconflictionSystem, DroneModel

system = UAVDeconflictionSystem(
    safety_radius=10.0,
    drone_model=DroneModel(max_speed_mps=25.0),  # ~Mavic 3
)

primary = [
    {"lat": 28.6139, "lon": 77.2090, "alt": 100, "time": 0},
    {"lat": 28.6200, "lon": 77.2200, "alt": 100, "time": 60},
]
others = [[
    {"lat": 28.6200, "lon": 77.2090, "alt": 100, "time": 0},
    {"lat": 28.6139, "lon": 77.2200, "alt": 100, "time": 60},
]]

result = system.check_conflicts(primary, others)
print(result["status"])              # "conflict_detected"
print(result["conflicts"][0]["min_distance"])
print(result["conflicts"][0]["probability"])
```

## Resolve it

```python
from resolver import Resolver

fix = Resolver(system).resolve(primary, others)
print(fix["strategy"])     # "TIME_SHIFT" | "ALT_OFFSET" | "LATERAL_REROUTE"
print(fix["delta"])
print(fix["new_mission"])  # the safe replacement plan
```

## Replay a real flight log

```bash
python main.py \
  --mavlink-log data/sample_flight_delhi.tlog \
  --no-fly-zones data/no_fly_zones_delhi.geojson
```

`mavlink_replay.load_mavlink_log` accepts `.tlog`, `.bin` (ArduPilot
DataFlash), and `.log` files.

## Run the API + UI

```bash
uvicorn api:app --reload
# open http://127.0.0.1:8000/docs    # auto-generated OpenAPI
# open http://127.0.0.1:8000/ui/      # Leaflet operator UI
```

## Run with PostGIS

```bash
docker compose up
# API now persists missions to a real PostgreSQL+PostGIS instance,
# spatial bbox queries via ST_Intersects work out of the box.
```

## Run tests

```bash
pytest -v
```

62+ tests across CCD, geodesy, geofence, MAVLink replay, resolver,
storage, FastAPI, WebSocket, and the SITL bridge.
