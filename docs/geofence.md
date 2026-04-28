# Geofence

Polygonal no-fly zones, altitude bands, and severity levels — all read
from standard GeoJSON FeatureCollections.

## Zone schema

```json
{
  "type": "Feature",
  "properties": {
    "name": "IGI Airport CTR (5 km)",
    "kind": "airport",
    "severity": "CRITICAL",
    "min_alt_m": 0,
    "max_alt_m": 1500
  },
  "geometry": {
    "type": "Polygon",
    "coordinates": [[ [lon, lat], ... ]]
  }
}
```

| Property      | Required | Notes                                                           |
|---------------|---------:|-----------------------------------------------------------------|
| `name`        | yes      | Human-readable label                                            |
| `kind`        | no       | Free-form: `airport`, `military`, `urban_dense`, `tfr`, …       |
| `severity`    | no       | `INFO` / `WARN` / `CRITICAL` (default `WARN`)                   |
| `min_alt_m`   | no       | Floor in metres (default `0`, surface)                          |
| `max_alt_m`   | no       | Ceiling in metres (default `∞`, unlimited)                      |

Zones with `severity = "CRITICAL"` flip the engine status to
`conflict_detected`. `WARN` and `INFO` surface in the result without
blocking.

## Loading

```python
from geofence import load_geojson_zones

zones = load_geojson_zones("data/no_fly_zones_delhi.geojson")
```

## Building zones programmatically

A circular CTR around an airport tower:

```python
from geofence import circular_zone

igi = circular_zone(
    name="IGI CTR",
    centre_lat=28.5562,
    centre_lon=77.1000,
    radius_m=5000,
    max_alt_m=1500,
    severity="CRITICAL",
    kind="airport",
)
```

## Intersection algorithm

For each mission segment in WGS84:

1. Build a 2-D `LineString` from `(lon, lat)`.
2. Skip the zone if the segment's altitude band doesn't overlap
   `[min_alt_m, max_alt_m]`.
3. Run Shapely's `intersection` against the zone polygon.
4. Map every intersection point back to the segment's parameter t,
   recover entry/exit time and altitude by linear interpolation.

ENU input works too — pass the `GeoFrame` so the engine can recover
lat/lon for the polygon test.
