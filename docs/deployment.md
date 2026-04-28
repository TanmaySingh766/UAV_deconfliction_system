# Deployment

## Local

```bash
uvicorn api:app --host 0.0.0.0 --port 8000
```

Works out of the box with the SQLite mission store.

## Docker (with PostGIS)

```bash
docker compose up --build
```

Brings up:

| Service | Image                 | Port | Notes                             |
|---------|-----------------------|-----:|-----------------------------------|
| `db`    | `postgis/postgis:16-3.4` | 5432 | Auto-creates `postgis` extension |
| `api`   | local build           | 8000 | Mounts `./data` read-only        |

`storage.MissionStore` auto-detects `DATABASE_URL` and switches to
PostGIS. The `bbox` column is `GEOMETRY(Polygon, 4326)` with a GiST index
so spatial filtering scales.

## Environment variables

| Var            | Default | Effect                                 |
|----------------|---------|----------------------------------------|
| `DATABASE_URL` | unset   | If set & psycopg2 installed → PostGIS  |

## Health and readiness

`GET /healthz` always returns 200 once the process is up. There is no
dependency-readiness probe today — if you mount this in Kubernetes you
should hit `/version` instead and check the `deps` block matches your
expectation.

## Scaling notes

- The CCD engine is pure-CPU and stateless — horizontally scale via
  multiple uvicorn workers behind nginx/Traefik.
- The R-tree is built per-request from the input. For large fleets
  (>500 active drones), pre-compute and cache the R-tree of the active
  airspace and pass mission diffs instead of full scenarios.
- The WebSocket loop is per-connection. One process can comfortably
  serve hundreds of concurrent telemetry streams; partition by
  geographic region for more.
