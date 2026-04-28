"""
storage.py
──────────
Mission persistence layer.

Default: SQLite (zero-config, just works).
Production: PostgreSQL + PostGIS when DATABASE_URL is set, e.g.:
    postgresql://uav:uav@localhost:5432/uav

Schema
──────
    missions(
        id           SERIAL PRIMARY KEY,
        name         TEXT,
        notes        TEXT,
        primary_path JSONB,                       -- canonical waypoint list
        others       JSONB,                       -- list of waypoint lists
        bbox         GEOMETRY(Polygon, 4326),     -- WGS84 bounding box (PostGIS only)
        created_at   TIMESTAMPTZ DEFAULT now()
    )

The PostGIS bbox column lets you do "find missions intersecting Delhi NCR"
spatial queries with ST_Intersects. The SQLite fallback stores a JSON bbox
field instead so you can still filter approximately in Python.
"""

from __future__ import annotations

import json
import os
import sqlite3
import time
from pathlib import Path
from typing import Any

try:
    import psycopg2
    import psycopg2.extras

    _HAS_PSYCOPG = True
except ImportError:
    _HAS_PSYCOPG = False


def _bbox_of(primary: list[dict]) -> dict[str, float] | None:
    """Compute lat/lon bbox if waypoints are WGS84, else None."""
    if not primary or "lat" not in primary[0]:
        return None
    lats = [float(wp["lat"]) for wp in primary]
    lons = [float(wp["lon"]) for wp in primary]
    return {
        "min_lat": min(lats),
        "max_lat": max(lats),
        "min_lon": min(lons),
        "max_lon": max(lons),
    }


# ──────────────────────────────────────────────────────────────────────────
#  MissionStore — auto-selects backend
# ──────────────────────────────────────────────────────────────────────────
class MissionStore:
    """Mission persistence. Uses PostgreSQL+PostGIS when DATABASE_URL is set,
    otherwise falls back to SQLite at ./data/missions.sqlite."""

    def __init__(self, database_url: str | None = None, sqlite_path: str | None = None):
        self.database_url = database_url or os.environ.get("DATABASE_URL")
        self.backend = "postgres" if (self.database_url and _HAS_PSYCOPG) else "sqlite"
        if self.backend == "sqlite":
            self.sqlite_path = sqlite_path or os.path.join("data", "missions.sqlite")
            Path(self.sqlite_path).parent.mkdir(parents=True, exist_ok=True)
        self._init_schema()

    # ── Connection helpers ──────────────────────────────────────────────
    def _conn(self):
        if self.backend == "postgres":
            return psycopg2.connect(self.database_url)
        return sqlite3.connect(self.sqlite_path)

    def _init_schema(self):
        if self.backend == "postgres":
            with self._conn() as c, c.cursor() as cur:
                cur.execute("CREATE EXTENSION IF NOT EXISTS postgis;")
                cur.execute("""
                        CREATE TABLE IF NOT EXISTS missions (
                            id            SERIAL PRIMARY KEY,
                            name          TEXT NOT NULL,
                            notes         TEXT,
                            primary_path  JSONB NOT NULL,
                            others        JSONB NOT NULL,
                            bbox          GEOMETRY(Polygon, 4326),
                            created_at    TIMESTAMPTZ DEFAULT now()
                        );
                    """)
                cur.execute("""
                        CREATE INDEX IF NOT EXISTS missions_bbox_gist
                        ON missions USING GIST (bbox);
                    """)
        else:
            with self._conn() as c:
                c.execute("""
                    CREATE TABLE IF NOT EXISTS missions (
                        id            INTEGER PRIMARY KEY AUTOINCREMENT,
                        name          TEXT NOT NULL,
                        notes         TEXT,
                        primary_path  TEXT NOT NULL,
                        others        TEXT NOT NULL,
                        bbox          TEXT,
                        created_at    REAL NOT NULL
                    );
                """)

    # ── CRUD ────────────────────────────────────────────────────────────
    def save(
        self, name: str, primary: list[dict], others: list[list[dict]], notes: str | None = None
    ) -> int:
        bbox = _bbox_of(primary)
        if self.backend == "postgres":
            with self._conn() as c, c.cursor() as cur:
                if bbox is not None:
                    cur.execute(
                        """
                            INSERT INTO missions (name, notes, primary_path, others, bbox)
                            VALUES (%s, %s, %s::jsonb, %s::jsonb,
                                ST_MakeEnvelope(%s, %s, %s, %s, 4326))
                            RETURNING id;
                        """,
                        (
                            name,
                            notes,
                            json.dumps(primary),
                            json.dumps(others),
                            bbox["min_lon"],
                            bbox["min_lat"],
                            bbox["max_lon"],
                            bbox["max_lat"],
                        ),
                    )
                else:
                    cur.execute(
                        """
                            INSERT INTO missions (name, notes, primary_path, others)
                            VALUES (%s, %s, %s::jsonb, %s::jsonb)
                            RETURNING id;
                        """,
                        (name, notes, json.dumps(primary), json.dumps(others)),
                    )
                return cur.fetchone()[0]
        else:
            with self._conn() as c:
                cur = c.execute(
                    """
                    INSERT INTO missions
                        (name, notes, primary_path, others, bbox, created_at)
                    VALUES (?, ?, ?, ?, ?, ?);
                """,
                    (
                        name,
                        notes,
                        json.dumps(primary),
                        json.dumps(others),
                        json.dumps(bbox) if bbox else None,
                        time.time(),
                    ),
                )
                return int(cur.lastrowid)

    def get(self, mission_id: int) -> dict[str, Any] | None:
        if self.backend == "postgres":
            with self._conn() as c:
                with c.cursor(cursor_factory=psycopg2.extras.RealDictCursor) as cur:
                    cur.execute(
                        """
                        SELECT id, name, notes, primary_path, others,
                               ST_AsGeoJSON(bbox) AS bbox_geojson, created_at
                        FROM missions WHERE id=%s
                    """,
                        (mission_id,),
                    )
                    row = cur.fetchone()
                    if row is None:
                        return None
                    return {
                        "id": row["id"],
                        "name": row["name"],
                        "notes": row["notes"],
                        "primary": row["primary_path"],
                        "others": row["others"],
                        "bbox_geojson": (
                            json.loads(row["bbox_geojson"]) if row["bbox_geojson"] else None
                        ),
                        "created_at": str(row["created_at"]),
                    }
        else:
            with self._conn() as c:
                c.row_factory = sqlite3.Row
                row = c.execute("SELECT * FROM missions WHERE id=?", (mission_id,)).fetchone()
                if row is None:
                    return None
                return {
                    "id": row["id"],
                    "name": row["name"],
                    "notes": row["notes"],
                    "primary": json.loads(row["primary_path"]),
                    "others": json.loads(row["others"]),
                    "bbox": json.loads(row["bbox"]) if row["bbox"] else None,
                    "created_at": row["created_at"],
                }

    def list_all(self) -> list[dict[str, Any]]:
        if self.backend == "postgres":
            with self._conn() as c:
                with c.cursor(cursor_factory=psycopg2.extras.RealDictCursor) as cur:
                    cur.execute("""
                        SELECT id, name, notes, created_at
                        FROM missions ORDER BY id DESC;
                    """)
                    return [dict(r) for r in cur.fetchall()]
        else:
            with self._conn() as c:
                c.row_factory = sqlite3.Row
                rows = c.execute(
                    "SELECT id, name, notes, created_at FROM missions ORDER BY id DESC;"
                ).fetchall()
                return [dict(r) for r in rows]

    def delete(self, mission_id: int) -> bool:
        if self.backend == "postgres":
            with self._conn() as c, c.cursor() as cur:
                cur.execute("DELETE FROM missions WHERE id=%s", (mission_id,))
                return cur.rowcount > 0
        else:
            with self._conn() as c:
                cur = c.execute("DELETE FROM missions WHERE id=?", (mission_id,))
                return cur.rowcount > 0
