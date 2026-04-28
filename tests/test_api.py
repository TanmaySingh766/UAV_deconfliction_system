import os
import sys
import unittest

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

# Skip the entire module if FastAPI / TestClient / starlette stack is missing.
try:
    from fastapi.testclient import TestClient

    import api

    HAS_FASTAPI = api._HAS_FASTAPI
except Exception:
    HAS_FASTAPI = False


@unittest.skipUnless(HAS_FASTAPI, "fastapi not installed")
class TestAPI(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Use an isolated SQLite DB for the API's MissionStore by switching
        # cwd to a tempdir so data/missions.sqlite is fresh.
        import os
        import tempfile

        cls.tmpdir = tempfile.mkdtemp()
        cls.cwd_before = os.getcwd()
        os.chdir(cls.tmpdir)
        # Reload api so its store points at the new cwd
        import importlib

        importlib.reload(api)
        cls.client = TestClient(api.app)

    @classmethod
    def tearDownClass(cls):
        import os
        import shutil

        os.chdir(cls.cwd_before)
        shutil.rmtree(cls.tmpdir, ignore_errors=True)

    def test_root_and_health(self):
        r = self.client.get("/")
        self.assertEqual(r.status_code, 200)
        self.assertIn("service", r.json())
        r = self.client.get("/healthz")
        self.assertEqual(r.json(), {"ok": True})

    def test_version_reports_deps(self):
        r = self.client.get("/version")
        self.assertEqual(r.status_code, 200)
        body = r.json()
        self.assertIn("deps", body)
        self.assertIn("rtree", body["deps"])

    def test_deconflict_clear(self):
        body = {
            "primary": [
                {"x": 0, "y": 0, "z": 0, "time": 0},
                {"x": 100, "y": 0, "z": 0, "time": 20},
            ],
            "others": [
                [{"x": 0, "y": 100, "z": 0, "time": 0}, {"x": 100, "y": 100, "z": 0, "time": 20}]
            ],
            "safety_radius": 5.0,
            "max_speed_mps": 100.0,
            "max_climb_mps": 50.0,
        }
        r = self.client.post("/deconflict", json=body)
        self.assertEqual(r.status_code, 200)
        self.assertEqual(r.json()["status"], "clear")

    def test_deconflict_with_resolve(self):
        body = {
            "primary": [
                {"x": 0, "y": 0, "z": 0, "time": 0},
                {"x": 100, "y": 0, "z": 0, "time": 20},
            ],
            "others": [
                [{"x": 0, "y": 0, "z": 0, "time": 0}, {"x": 100, "y": 0, "z": 0, "time": 20}]
            ],
            "safety_radius": 5.0,
            "max_speed_mps": 200.0,
            "max_climb_mps": 200.0,
            "resolve": True,
        }
        r = self.client.post("/deconflict", json=body)
        self.assertEqual(r.status_code, 200)
        data = r.json()
        self.assertEqual(data["status"], "conflict_detected")
        self.assertIn("resolution", data)
        self.assertTrue(data["resolution"]["resolved"])

    def test_missions_crud(self):
        rec = {
            "name": "demo",
            "primary": [
                {"lat": 28.61, "lon": 77.20, "alt": 100, "time": 0},
                {"lat": 28.62, "lon": 77.21, "alt": 100, "time": 30},
            ],
            "others": [],
            "notes": "test",
        }
        r = self.client.post("/missions", json=rec)
        self.assertEqual(r.status_code, 200)
        mid = r.json()["id"]

        r = self.client.get(f"/missions/{mid}")
        self.assertEqual(r.status_code, 200)
        self.assertEqual(r.json()["name"], "demo")

        r = self.client.get("/missions")
        self.assertGreaterEqual(len(r.json()["missions"]), 1)

        r = self.client.delete(f"/missions/{mid}")
        self.assertEqual(r.status_code, 200)

        r = self.client.get(f"/missions/{mid}")
        self.assertEqual(r.status_code, 404)

    def test_websocket_telemetry(self):
        with self.client.websocket_connect("/ws/telemetry") as ws:
            ws.send_json(
                {
                    "primary": [
                        {"x": 0, "y": 0, "z": 0, "time": 0},
                        {"x": 50, "y": 0, "z": 0, "time": 10},
                    ],
                    "others": [],
                    "safety_radius": 5.0,
                    "max_speed_mps": 100.0,
                    "max_climb_mps": 50.0,
                }
            )
            data = ws.receive_json()
            self.assertEqual(data["status"], "clear")


if __name__ == "__main__":
    unittest.main()
