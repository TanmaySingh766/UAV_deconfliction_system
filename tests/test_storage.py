import os
import sys
import tempfile
import unittest

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from storage import MissionStore


class TestSqliteStore(unittest.TestCase):
    """Always exercises the SQLite backend (no Postgres required)."""

    def setUp(self):
        self.tmpdir = tempfile.mkdtemp()
        self.path = os.path.join(self.tmpdir, "missions.sqlite")
        # Force SQLite by passing no DATABASE_URL
        self.store = MissionStore(database_url=None, sqlite_path=self.path)

    def tearDown(self):
        import shutil

        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def test_save_and_get_roundtrip_wgs84(self):
        primary = [
            {"lat": 28.61, "lon": 77.20, "alt": 100, "time": 0},
            {"lat": 28.62, "lon": 77.21, "alt": 100, "time": 30},
        ]
        others = [
            [
                {"lat": 28.62, "lon": 77.20, "alt": 100, "time": 0},
                {"lat": 28.61, "lon": 77.21, "alt": 100, "time": 30},
            ]
        ]
        mid = self.store.save("test mission", primary, others, notes="hello")
        self.assertIsInstance(mid, int)

        rec = self.store.get(mid)
        self.assertEqual(rec["name"], "test mission")
        self.assertEqual(rec["notes"], "hello")
        self.assertEqual(len(rec["primary"]), 2)
        self.assertEqual(len(rec["others"]), 1)
        # Bounding box should be computed
        self.assertIsNotNone(rec["bbox"])
        self.assertAlmostEqual(rec["bbox"]["min_lat"], 28.61)
        self.assertAlmostEqual(rec["bbox"]["max_lon"], 77.21)

    def test_save_and_get_roundtrip_enu(self):
        primary = [{"x": 0, "y": 0, "z": 0, "time": 0}, {"x": 50, "y": 0, "z": 0, "time": 10}]
        mid = self.store.save("enu", primary, [])
        rec = self.store.get(mid)
        self.assertEqual(rec["primary"][0]["x"], 0)
        # No bbox for non-WGS84 input
        self.assertIsNone(rec["bbox"])

    def test_list_and_delete(self):
        a = self.store.save("a", [{"x": 0, "y": 0, "time": 0}], [])
        b = self.store.save("b", [{"x": 0, "y": 0, "time": 0}], [])
        listed = self.store.list_all()
        ids = [m["id"] for m in listed]
        self.assertIn(a, ids)
        self.assertIn(b, ids)

        self.assertTrue(self.store.delete(a))
        self.assertIsNone(self.store.get(a))
        self.assertFalse(self.store.delete(99999))


if __name__ == "__main__":
    unittest.main()
