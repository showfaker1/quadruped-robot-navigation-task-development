"""Point the catalog only at synthetic Lightning runs under a temporary home."""

import hashlib
import json
from pathlib import Path
import shutil
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from catalog import Catalog, PATROL, grid, write
from mapdata import inspect_run, make_loop
import portable


def make_run(runs, number):
    tag = f"live_g2p5trial_20261201-201328-{number:09d}"
    run = runs / tag
    folder = grid(run)
    folder.mkdir(parents=True)
    (run / "lightning-live.yaml").write_bytes(f"system:\n  map_path: ./data/{tag}\n".encode())
    (run / "data/path_test.txt").write_bytes(b"1 2 3\n")
    (folder / "index.txt").write_bytes(b"0 0 0\n0 0 0 0.pcd\n# functional points\n")
    for filename in ("global.pcd", "0.pcd"):
        (folder / filename).write_bytes(
            b"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity timestamp\nSIZE 4 4 4 4 8\nTYPE F F F F F\nCOUNT 1 1 1 1 1\nWIDTH 1\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 1\nDATA ascii\n0 0 0 1 1\n"
        )
    (folder / "map.yaml").write_bytes(
        b"image: map.pgm\nresolution: 1\norigin: [0,0,0]\nnegate: 0\n"
        b"free_thresh: 0.25\noccupied_thresh: 0.65\n"
    )
    (folder / "map.pgm").write_bytes(b"P5\n4 2\n255\n" + bytes([number]) + b"\xff" * 7)
    route = make_loop(
        run,
        {
            "frame_id": "map",
            "map_sha256": {Path(k).name: v for k, v in inspect_run(run, False).items()},
            "waypoints": [
                {"id": "wp_1", "x": 0.5, "y": 0.5},
                {"id": "wp_2", "x": number + 0.5, "y": 0.5},
            ],
        },
    )
    return run, route


class CatalogTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        try:
            (root / "probe").symlink_to("dummy", target_is_directory=True)
        except OSError as exc:
            self.skipTest(str(exc))
        self.c = Catalog(root / "home", root / "state")
        self.a, self.ra = make_run(self.c.runs, 1)
        self.b, self.rb = make_run(self.c.runs, 2)

    def pointers(self):
        return self.c.current(), self.c.current("previous")

    def test_previous_toggles_and_survives_reload(self):
        self.assertEqual(self.pointers(), (None, None))
        self.c.register("A", self.a)
        self.c.register("B", self.b, activate=False)
        self.assertEqual(self.pointers(), ("A", None))
        self.assertEqual(self.c.names(), ["A", "B"])
        self.c.switch("B")
        self.c.switch("B")
        self.assertEqual(self.pointers(), ("B", "A"))
        self.c = Catalog(self.c.home, self.c.state)
        self.c.switch(self.c.current("previous"))
        self.assertEqual(self.pointers(), ("A", "B"))
        self.assertEqual(self.c.get(), self.a)
        self.c.switch(self.c.current("previous"))
        self.assertEqual(self.pointers(), ("B", "A"))

    def test_changed_map_never_activated(self):
        self.c.register("A", self.a)
        self.c.register("B", self.b)
        # A still parses, but its non-grid data no longer matches its registration.
        (grid(self.a) / "0.pcd").write_bytes(b"updated tile")
        with self.assertRaises(ValueError):
            self.c.get("A")
        with self.assertRaises(ValueError):
            self.c.switch("A")
        self.assertEqual(self.pointers(), ("B", "A"))
        self.assertEqual(self.c.get(), self.b)

    def test_duplicate_map_or_route_keeps_original(self):
        self.c.register("A", self.a, {"r": self.ra})
        route_file, _ = self.c.route()
        original = route_file.read_bytes()
        with self.assertRaises(ValueError):
            self.c.register("A", self.b, {"r": self.rb})
        with self.assertRaises(ValueError):
            self.c.add_route("r", dict(self.ra, id="updated"))
        self.assertEqual(self.c.get(), self.a)
        self.assertEqual(route_file.read_bytes(), original)
        self.assertEqual(self.pointers(), ("A", None))

    def test_selected_route_is_per_map(self):
        self.c.register("一楼", self.a, {"巡检": self.ra})
        other = dict(self.ra, id="return")
        self.assertEqual(self.c.add_route("回程", other), 2)
        self.c.register("二楼", self.b, {"巡检": self.rb})
        self.assertEqual(self.c.routes(), ["巡检"])
        self.assertEqual(self.c.route()[1], self.rb)
        with self.assertRaises(ValueError):
            self.c.add_route("回程", other)
        self.assertEqual(self.c.route()[1], self.rb)
        self.c.switch("一楼")
        self.assertEqual(self.c.route(), (self.c.folder("一楼") / "routes/回程.json", other))
        self.assertEqual(self.c.route("巡检")[1], self.ra)
        self.assertEqual(self.c.route("巡检", "二楼")[1], self.rb)

    def test_mismatched_route_blocks_registration_and_later_switch(self):
        self.c.register("A", self.a, {"r": self.ra})
        with self.assertRaises(ValueError):
            self.c.register("B", self.b, {"r": self.ra})
        self.assertEqual(self.c.names(), ["A"])
        self.c.register("B", self.b, {"r": self.rb}, activate=False)
        bad = self.c.folder("B") / "routes/r.json"
        bad.write_bytes(self.c.route()[0].read_bytes())
        with self.assertRaises(ValueError):
            self.c.switch("B")
        self.assertEqual(self.pointers(), ("A", None))
        self.assertEqual(self.c.route()[1], self.ra)


class SnapshotTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        try:
            (root / "probe").symlink_to("dummy", target_is_directory=True)
        except OSError as exc:
            self.skipTest(str(exc))
        self.home = root / "home"
        managed = self.home / "lite3"
        self.layout = SimpleNamespace(
            maps=managed / "data/maps",
            runs=managed / "work/runs",
            light=managed / "apps/lightning",
            nav=managed / "apps/nav",
            legacy_home=root / "legacy",
        )
        self.legacy = Catalog(self.layout.legacy_home, root / "legacy-state")
        self.c = Catalog(self.home, managed / "state", layout=self.layout)
        self.a, self.ra = make_run(self.c.runs, 1)
        self.b, self.rb = make_run(self.legacy.runs, 2)
        self.archive = root / "backup.zip"

    def test_snapshot_is_independent_and_integrity_checked(self):
        c = self.c
        (self.a / "debug.log").write_bytes(b"excluded")
        hashes = inspect_run(self.a)
        c.register("新地图", self.a, {"巡检": self.ra})
        self.assertTrue(c.matches("新地图", self.a))
        saved = c.get()
        self.assertEqual(saved, self.layout.maps / "新地图" / "payload" / self.a.name)
        self.assertFalse(any(p.is_symlink() for p in c.folder("新地图").rglob("*")))
        self.assertFalse((saved / "debug.log").exists())
        self.assertNotEqual(
            (grid(saved) / "0.pcd").stat().st_ino, (grid(self.a) / "0.pcd").stat().st_ino
        )
        (grid(self.a) / "0.pcd").write_bytes(b"modified at source")
        self.assertFalse(c.matches("新地图", self.a))
        shutil.rmtree(self.a)
        c = Catalog(self.home, c.state, self.layout)
        self.assertEqual(inspect_run(c.get()), hashes)
        self.assertEqual(c.route()[1], self.ra)
        summary = c.summary()
        self.assertEqual(summary["source"], str(self.a))
        self.assertEqual(summary["source_kind"], "run")
        self.assertEqual(summary["selected"], "巡检")
        self.assertEqual(summary["routes"], ["巡检"])
        self.assertEqual(summary["file_count"], len(hashes))
        self.assertEqual(summary["size_bytes"], sum((saved / p).stat().st_size for p in hashes))
        self.assertEqual(summary["map_sha256"], self.ra["map_sha256"])
        (grid(saved) / "0.pcd").write_bytes(b"changed archived tile")
        with self.assertRaises(ValueError):
            c.get()

    def test_legacy_import_and_repeated_lab_init(self):
        c = self.c
        self.assertEqual(c.import_run(self.b.name), self.b)
        with self.assertRaises(ValueError):
            c.run(self.b.name)
        route = self.legacy.nav / "waypoints" / self.b.name / PATROL
        write(route, self.rb)
        digest = hashlib.sha256(route.read_bytes()).hexdigest()
        canonical = hashlib.sha256(json.dumps(self.rb, sort_keys=True).encode()).hexdigest()
        with (
            patch("catalog.LAB", self.b.name),
            patch("catalog.PATROL_SHA", digest),
            patch("catalog.PATROL_JSON_SHA", canonical),
        ):
            c.init_lab()
            c.register("A", self.a)
            c.init_lab()
            self.assertEqual(c.current(), "lab01")
            self.assertEqual(c.current("previous"), "A")
            # A smaller legacy backup can still have the run and the route
            # but lose its large PCDs. Never read that run over the snapshot.
            (grid(self.b) / "global.pcd").unlink()
            c.init_lab()
            self.assertTrue((grid(c.get()) / "global.pcd").is_file())
            shutil.rmtree(self.layout.legacy_home)
            c.init_lab()
            self.assertEqual(c.route()[1], self.rb)
            portable.pack(c.get(), {"patrol01": self.rb}, self.archive, "lab01")
            other = SimpleNamespace(**vars(self.layout))
            other.maps = self.home / "restored"
            restored = Catalog(self.home, c.state, other)
            restored.register_zip(self.archive)
            restored.init_lab()
            self.assertEqual(restored.route()[1], self.rb)
            c.switch(c.current("previous"))
            self.assertEqual(c.current(), "A")
            write(c.folder("lab01") / "routes/patrol01.json", dict(self.rb, id="edited"))
            with self.assertRaises(ValueError):
                c.init_lab()
            self.assertEqual(c.current(), "A")

    def test_zip_roundtrip_same_tag_isolated_default_preserved(self):
        c = self.c
        c.register("A", self.a, {"a": self.ra, "z": dict(self.ra, id="alt")})
        portable.pack(
            c.get(), {key: c.route(key)[1] for key in c.routes()}, self.archive, "B", selected="z"
        )
        (grid(self.a) / "global.pcd").write_bytes(b"unrelated file")
        before = inspect_run(self.a)
        self.assertEqual(c.register_zip(self.archive, activate=False), "B")
        self.assertEqual(c.current(), "A")
        self.assertEqual(c.summary("B")["source_kind"], "zip")
        self.assertEqual(c.summary("B")["selected"], "z")
        self.assertNotEqual(c.get("A"), c.get("B"))
        self.assertEqual(inspect_run(self.a), before)
        self.assertEqual(c.register_zip(self.archive, name="C"), "C")
        self.assertEqual(c.route()[1]["id"], "alt")
        self.assertEqual(c.current("previous"), "A")
        with self.assertRaises(ValueError):
            c.register_zip(self.archive, "A")
        self.assertEqual(c.current(), "C")
        self.assertEqual(set(c.names()), {"A", "B", "C"})

    def test_zip_import_does_not_create_or_require_runs(self):
        portable.pack(self.b, {}, self.archive, "B")
        shutil.rmtree(self.c.runs)
        self.c.register_zip(self.archive)
        self.assertFalse(self.c.runs.exists())
        self.assertEqual(inspect_run(self.c.get()), inspect_run(self.b))
        self.archive.write_bytes(b"broken")
        with self.assertRaises(ValueError):
            self.c.register_zip(self.archive, name="C")
        self.assertEqual({p.name for p in self.c.maps.iterdir()}, {"B", "active"})
        self.assertFalse(self.c.runs.exists())

    def test_failed_registration_rolls_back_staging_and_both_pointers(self):
        c = self.c
        c.register("A", self.a)
        c.register("B", self.b)
        with patch("portable._transfer", side_effect=OSError("full")):
            with self.assertRaises(OSError):
                c.register("C", self.a)
        real = c.pointer

        def fail_active(key, value):
            if key == "active":
                raise OSError("activation interrupted")
            return real(key, value)

        with patch.object(c, "pointer", side_effect=fail_active):
            with self.assertRaises(OSError):
                c.register("C", self.a)
        self.assertEqual(c.current(), "B")
        self.assertEqual(c.current("previous"), "A")
        self.assertEqual({p.name for p in c.maps.iterdir()}, {"A", "B", "active", "previous"})
        self.assertEqual(inspect_run(c.get("B")), inspect_run(self.b))

    def test_payload_link_cannot_reintroduce_dependency(self):
        self.c.register("A", self.a)
        saved = self.c.get()
        saved.rename(saved.with_name("other"))
        saved.symlink_to(self.a, target_is_directory=True)
        with self.assertRaises(ValueError):
            self.c.get()
        with self.assertRaises(ValueError):
            self.c.get(verify=False)


if __name__ == "__main__":
    unittest.main()
