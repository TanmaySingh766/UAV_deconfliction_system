# API Reference

Live OpenAPI schema is auto-generated at `/docs` (Swagger UI) and `/redoc`.

## Endpoints

### `GET /`
Service metadata.
```json
{ "service": "uav-deconfliction", "version": "0.4.0", "docs": "/docs" }
```

### `GET /healthz`
Liveness. Always `{ "ok": true }` while the process is up.

### `GET /version`
Reports which optional dependencies are available.
```json
{
  "version": "0.4.0",
  "deps": { "rtree": true, "pyproj": true, "shapely": true, "pymavlink": true }
}
```

### `POST /deconflict`
Strategic deconfliction. Body:

```json
{
  "primary": [
    { "lat": 28.6139, "lon": 77.2090, "alt": 100, "time": 0 },
    { "lat": 28.6200, "lon": 77.2200, "alt": 100, "time": 60 }
  ],
  "others": [[
    { "lat": 28.6200, "lon": 77.2090, "alt": 100, "time": 0 },
    { "lat": 28.6139, "lon": 77.2200, "alt": 100, "time": 60 }
  ]],
  "safety_radius": 10.0,
  "max_speed_mps": 25.0,
  "max_climb_mps": 6.0,
  "no_fly_zones": null,
  "resolve": false
}
```

Response includes the engine envelope (status, conflicts, geofence
violations, summary, feasibility) and, if `resolve=true` and a conflict
was found, an additional `resolution` block from the resolver.

### `POST /resolve`
Same body as `/deconflict`. Always runs the resolver — useful when the
client only wants a fix, not the full diagnostic envelope.

### `POST /missions`
Persist a mission to the configured store (PostGIS or SQLite).
```json
{
  "name": "My Test Flight",
  "primary": [...],
  "others": [...],
  "notes": "optional"
}
```

### `GET /missions`
List mission metadata (id, name, notes, created_at).

### `GET /missions/{id}`
Fetch one mission with its waypoints.

### `DELETE /missions/{id}`
Delete one mission.

### `WS /ws/telemetry`
Tactical streaming loop. Send the same shape as `/deconflict` per frame;
get back `{ status, conflicts, geofence_violations, summary }` for each.

```js
const ws = new WebSocket("ws://localhost:8000/ws/telemetry");
ws.onopen = () => ws.send(JSON.stringify({
  primary: [...], others: [...], safety_radius: 10.0,
  max_speed_mps: 25.0, max_climb_mps: 6.0,
}));
ws.onmessage = (e) => console.log(JSON.parse(e.data));
```
