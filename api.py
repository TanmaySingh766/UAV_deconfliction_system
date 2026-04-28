"""
api.py
──────
FastAPI service exposing the UAV deconfliction engine.

Endpoints
─────────
    GET  /                          - meta/health
    GET  /healthz                   - liveness probe
    GET  /version                   - build info + dependency report

    POST /deconflict                - strategic deconfliction
        Body:
          {
            "primary":      [{"lat","lon","alt","time"} | {"x","y","z","time"}, …],
            "others":       [[…], …],
            "safety_radius": float,
            "max_speed_mps": float,
            "no_fly_zones":  GeoJSON FeatureCollection (optional),
            "resolve":       bool   # if true, also propose a fix
          }

    POST /resolve                   - shortcut for resolver
        Same body as /deconflict, always runs the resolver.

    POST /missions                  - persist a mission (PostGIS / SQLite)
    GET  /missions                  - list persisted missions
    GET  /missions/{id}             - fetch one
    DELETE /missions/{id}           - delete one

    WS   /ws/telemetry              - tactical loop. Client sends
                                       {"primary":…, "others":…} frames
                                       and gets back conflict updates in
                                       real-time.

Run
───
    uvicorn api:app --reload --host 0.0.0.0 --port 8000
"""

from __future__ import annotations

import json
from typing import Any

try:
    from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
    from fastapi.middleware.cors import CORSMiddleware
    from fastapi.staticfiles import StaticFiles
    from pydantic import BaseModel, Field

    _HAS_FASTAPI = True
except ImportError:
    _HAS_FASTAPI = False

from conflict_checker import DroneModel, UAVDeconflictionSystem
from geofence import NoFlyZone, load_geojson_zones
from resolver import Resolver
from storage import MissionStore

# ──────────────────────────────────────────────────────────────────────────
#  Pydantic schemas
# ──────────────────────────────────────────────────────────────────────────
if _HAS_FASTAPI:

    class Waypoint(BaseModel):
        # Either ENU (x,y,z) or WGS84 (lat,lon,alt). All optional; we sniff.
        x: float | None = None
        y: float | None = None
        z: float | None = None
        lat: float | None = None
        lon: float | None = None
        alt: float | None = None
        time: float

        def to_dict(self) -> dict[str, Any]:
            d = self.model_dump(exclude_none=True)
            return d

    class DeconflictRequest(BaseModel):
        primary: list[Waypoint]
        others: list[list[Waypoint]] = Field(default_factory=list)
        safety_radius: float = 5.0
        max_speed_mps: float = 25.0
        max_climb_mps: float = 6.0
        no_fly_zones: dict[str, Any] | None = None
        resolve: bool = False

    class MissionRecord(BaseModel):
        name: str
        primary: list[Waypoint]
        others: list[list[Waypoint]] = Field(default_factory=list)
        notes: str | None = None


# ──────────────────────────────────────────────────────────────────────────
#  FastAPI app
# ──────────────────────────────────────────────────────────────────────────
def _build_app():
    if not _HAS_FASTAPI:
        raise ImportError("fastapi is required. pip install fastapi uvicorn")

    app = FastAPI(
        title="UAV Strategic Deconfliction API",
        version="0.4.0",
        description=(
            "Closed-form CCD + R-tree pruning, probabilistic conflict, "
            "kinematic feasibility, geofence enforcement, MAVLink replay, "
            "and a 3-tier strategic resolver."
        ),
    )

    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_credentials=False,
        allow_methods=["*"],
        allow_headers=["*"],
    )

    store = MissionStore()

    # Helpers ─────────────────────────────────────────────────────────────
    def _zones_from_geojson(gj: dict[str, Any] | None) -> list[NoFlyZone]:
        if not gj:
            return []
        # Reuse geofence loader by writing to memory then parsing
        import os
        import tempfile

        with tempfile.NamedTemporaryFile(
            "w", delete=False, suffix=".geojson", encoding="utf-8"
        ) as f:
            json.dump(gj, f)
            tmp = f.name
        try:
            return load_geojson_zones(tmp)
        finally:
            try:
                os.unlink(tmp)
            except Exception:
                pass

    def _build_system(req) -> UAVDeconflictionSystem:
        return UAVDeconflictionSystem(
            safety_radius=req.safety_radius,
            drone_model=DroneModel(
                max_speed_mps=req.max_speed_mps,
                max_climb_mps=req.max_climb_mps,
                max_descent_mps=req.max_climb_mps,
            ),
            no_fly_zones=_zones_from_geojson(req.no_fly_zones),
        )

    def _wps(wps: list[Waypoint]) -> list[dict]:
        return [w.to_dict() for w in wps]

    # Routes ──────────────────────────────────────────────────────────────
    @app.get("/")
    def root():
        return {
            "service": "uav-deconfliction",
            "version": "0.4.0",
            "docs": "/docs",
        }

    @app.get("/healthz")
    def healthz():
        return {"ok": True}

    @app.get("/version")
    def version():
        from conflict_checker import _HAS_RTREE
        from geo import _HAS_PYPROJ
        from geofence import _HAS_SHAPELY
        from mavlink_replay import _HAS_PYMAVLINK

        return {
            "version": "0.4.0",
            "deps": {
                "rtree": _HAS_RTREE,
                "pyproj": _HAS_PYPROJ,
                "shapely": _HAS_SHAPELY,
                "pymavlink": _HAS_PYMAVLINK,
            },
        }

    @app.post("/deconflict")
    def deconflict(req: DeconflictRequest):
        system = _build_system(req)
        primary = _wps(req.primary)
        others = [_wps(o) for o in req.others]
        result = system.check_conflicts(primary, others)
        if req.resolve and result["status"] != "clear":
            resolver = Resolver(system)
            result["resolution"] = resolver.resolve(primary, others)
        return result

    @app.post("/resolve")
    def resolve(req: DeconflictRequest):
        system = _build_system(req)
        primary = _wps(req.primary)
        others = [_wps(o) for o in req.others]
        resolver = Resolver(system)
        return resolver.resolve(primary, others)

    @app.post("/scene")
    def scene(req: DeconflictRequest):
        """Return a single payload the 3-D simulation viewer needs.

        Always projects everything to a shared ENU frame (anchored on the
        primary's first waypoint when WGS84 is supplied) so the renderer can
        treat positions as plain metres. Includes: missions, conflicts,
        optional resolution, geofence polygons in ENU, kinematic feasibility
        report, and the time window."""
        from geo import GeoFrame, convert_missions_to_enu, detect_format

        system = _build_system(req)
        primary_in = _wps(req.primary)
        others_in = [_wps(o) for o in req.others]

        # Run the engine (also drives status/conflicts/geofence/feasibility)
        result = system.check_conflicts(primary_in, others_in)

        # Project to ENU for rendering
        if detect_format(primary_in) == "wgs84":
            primary_enu, others_enu, frame = convert_missions_to_enu(primary_in, others_in)
        else:
            primary_enu = [dict(wp) for wp in primary_in]
            others_enu = [[dict(wp) for wp in p] for p in others_in]
            frame = GeoFrame(0.0, 0.0, 0.0)

        # Project geofence polygons to ENU too (lon/lat → e/n at z=0)
        zones_enu: list[dict] = []
        for z in system.no_fly_zones:
            geom = z.polygon
            polys = list(geom.geoms) if geom.geom_type == "MultiPolygon" else [geom]
            rings: list[list[list[float]]] = []
            for poly in polys:
                ring = []
                for lon, lat in poly.exterior.coords:
                    e, n, _ = frame.wgs84_to_enu(lat, lon, 0.0)
                    ring.append([e, n])
                rings.append(ring)
            zones_enu.append(
                {
                    "name": z.name,
                    "kind": z.kind,
                    "severity": z.severity,
                    "min_alt_m": z.min_alt_m,
                    "max_alt_m": (z.max_alt_m if z.max_alt_m != float("inf") else 1000.0),
                    "rings": rings,
                }
            )

        # Optional resolver fix
        resolution_enu = None
        if req.resolve and result["status"] != "clear":
            res = Resolver(system).resolve(primary_in, others_in)
            new_mission_enu = res["new_mission"]
            if new_mission_enu and detect_format(new_mission_enu) == "wgs84":
                new_mission_enu, _ = convert_missions_to_enu(new_mission_enu, [])[:2]
            resolution_enu = {
                "resolved": res["resolved"],
                "strategy": res["strategy"],
                "cost": res["cost"],
                "delta": res["delta"],
                "new_mission": new_mission_enu,
            }

        # Compute time window
        all_paths = [primary_enu, *others_enu]
        all_t = [wp["time"] for path in all_paths for wp in path]
        t0 = min(all_t) if all_t else 0.0
        t1 = max(all_t) if all_t else 1.0

        return {
            "frame": {"ref_lat": frame.ref_lat, "ref_lon": frame.ref_lon},
            "primary": primary_enu,
            "others": others_enu,
            "conflicts": result["conflicts"],
            "geofence": zones_enu,
            "feasibility": result["feasibility"],
            "summary": result["summary"],
            "status": result["status"],
            "resolution": resolution_enu,
            "time": {"start": t0, "end": t1},
            "safety_radius": system.safety_radius,
        }

    @app.post("/missions")
    def create_mission(rec: MissionRecord):
        mid = store.save(rec.name, _wps(rec.primary), [_wps(o) for o in rec.others], rec.notes)
        return {"id": mid, "name": rec.name}

    @app.get("/missions")
    def list_missions():
        return {"missions": store.list_all()}

    @app.get("/missions/{mission_id}")
    def get_mission(mission_id: int):
        rec = store.get(mission_id)
        if rec is None:
            raise HTTPException(404, "mission not found")
        return rec

    @app.delete("/missions/{mission_id}")
    def delete_mission(mission_id: int):
        ok = store.delete(mission_id)
        if not ok:
            raise HTTPException(404, "mission not found")
        return {"deleted": mission_id}

    @app.websocket("/ws/telemetry")
    async def ws_telemetry(ws: WebSocket):
        """Tactical loop. Client streams frames:
            {"primary":[…], "others":[[…]], "safety_radius":5.0}
        Server replies with the engine result for each frame."""
        await ws.accept()
        try:
            while True:
                frame = await ws.receive_json()
                req = DeconflictRequest(**frame)
                system = _build_system(req)
                primary = _wps(req.primary)
                others = [_wps(o) for o in req.others]
                result = system.check_conflicts(primary, others)
                await ws.send_json(
                    {
                        "status": result["status"],
                        "conflicts": result["conflicts"],
                        "geofence_violations": result.get("geofence_violations", []),
                        "summary": result["summary"],
                    }
                )
        except WebSocketDisconnect:
            return
        except Exception as exc:
            try:
                await ws.send_json({"error": str(exc)})
            except Exception:
                pass

    # Static UI (mounted only if folder exists)
    import os

    web_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")
    if os.path.isdir(web_dir):
        app.mount("/ui", StaticFiles(directory=web_dir, html=True), name="ui")

    return app


app = _build_app() if _HAS_FASTAPI else None
