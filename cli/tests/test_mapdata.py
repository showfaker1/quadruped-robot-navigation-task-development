"""Hardware-free grid, point and Lightning manifest regression tests."""

from copy import deepcopy
import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mapdata import inspect_run, make_loop, validate_loop


class MapTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.run_dir = Path(directory.name) / "trial"
        self.folder = self.run_dir / "data/trial"
        self.folder.mkdir(parents=True)
        self.meta = {
            "image": "map.pgm",
            "mode": "trinary",
            "width": 4,
            "height": 2,
            "resolution": 0.25,
            "origin": [0, 0, 0],
            "negate": 0,
            "occupied_thresh": 0.65,
            "free_thresh": 0.25,
        }
        self.pgm = self.folder / "map.pgm"
        self.config = self.folder / "map.yaml"
        self.pixels = bytes([10, 128, 0, 254, 254, 254, 254, 254])
        self.pgm.write_bytes(b"P5\n# top left pixel is LF\n4 2\n255\n" + self.pixels)
        self.config.write_text(yaml.safe_dump(self.meta), encoding="utf-8")
        self.raw = {
            "frame_id": "map",
            "id": "trial_1",
            "map_sha256": self.hashes(),
            "waypoints": [{"id": "wp_1", "x": 0, "y": 0.1}, {"id": "wp_2", "x": 0.48, "y": 0.1}],
        }

    def hashes(self):
        return {f.name: hashlib.sha256(f.read_bytes()).hexdigest() for f in (self.config, self.pgm)}

    def build_full(self):
        (self.run_dir / "lightning-live.yaml").write_bytes(b"system:\n  map_path: ./data/trial\n")
        (self.run_dir / "data/path_20261201.txt").write_bytes(b"1 2 3\n")
        (self.folder / "index.txt").write_bytes(
            b"0 0 0\n0 0 0 ./data/trial//0.pcd\n2 -1 0 ./data/trial//2.pcd\n"
            b"# functional points\nstart 0 0 0 0 0 0 1\n"
        )
        for name in ("global.pcd", "0.pcd", "2.pcd"):
            (self.folder / name).write_bytes(b"opaque-pcd")

    def test_offline_vs_full(self):
        raster = {f"data/trial/{name}": value for name, value in self.hashes().items()}
        self.assertEqual(inspect_run(self.run_dir, full=False), raster)
        with self.assertRaises((ValueError, OSError)):
            inspect_run(self.run_dir)
        self.build_full()
        full = {
            f.relative_to(self.run_dir).as_posix(): hashlib.sha256(f.read_bytes()).hexdigest()
            for f in self.run_dir.rglob("*")
            if f.is_file()
        }
        self.assertEqual(inspect_run(self.run_dir), full)
        self.assertEqual(inspect_run(self.run_dir, False), raster)
        for key in full:
            f = self.run_dir / key
            original = f.read_bytes()
            with self.subTest(missing=key):
                f.unlink()
                with self.assertRaises((ValueError, OSError)):
                    inspect_run(self.run_dir)
                f.write_bytes(b"")
                with self.assertRaises(ValueError):
                    inspect_run(self.run_dir)
                f.write_bytes(original)

    def test_index_must_be_local_and_consistent(self):
        self.build_full()
        index = self.folder / "index.txt"
        for line in (
            "",
            "0 0 0 ../0.pcd",
            "0 0 0 /0.pcd",
            "0 0 0 C:\\0.pcd",
            "0 0 0 ./data/other/0.pcd",
            "0 0 0 2.pcd",
            "0 0 0 0.pcd\n0 1 1 0.pcd",
            "0 0 0 0.pcd\n# functional points\nstart nan 1 2 3 4 5 6",
        ):
            with self.subTest(line=line), self.assertRaises(ValueError):
                index.write_bytes(f"0 0 0\n{line}\n# functional points\n".encode())
                inspect_run(self.run_dir)

    def test_config_must_be_local(self):
        self.build_full()
        (self.run_dir / "lightning-live.yaml").write_bytes(b"system: {map_path: ../trial}")
        with self.assertRaises(ValueError):
            inspect_run(self.run_dir)
        with self.assertRaises(ValueError):
            inspect_run(self.run_dir / ".." / "trial", False)

    def test_symlinks_rejected(self):
        self.build_full()
        alias = self.run_dir.parent / "alias"
        try:
            alias.symlink_to(self.run_dir.parent, target_is_directory=True)
        except OSError as exc:
            self.skipTest(str(exc))
        with self.assertRaises(ValueError):
            inspect_run(alias / "trial", False)
        self.pgm.unlink()
        self.pgm.symlink_to(self.config)
        with self.assertRaises(ValueError):
            inspect_run(self.run_dir, False)

    def test_pgm_header_and_size(self):
        for raw in (
            b"P2\n4 2\n255\n" + self.pixels,
            b"P5\n4 2\n65535\n" + self.pixels,
            b"P5\n4 2\n255\n" + self.pixels[1:],
            b"P5\n4 2\n255\n" + self.pixels + b"X",
            b"P5\n# no end",
            b"P5\n2 4\n255\n" + self.pixels,
        ):
            self.pgm.write_bytes(raw)
            with self.subTest(raw=raw), self.assertRaises(ValueError):
                inspect_run(self.run_dir, False)
        self.pgm.write_bytes(b"P5\r\n4 2\r\n255\r\n" + self.pixels)
        self.assertEqual(len(inspect_run(self.run_dir, False)), 2)

    def test_yaml_safe_and_compatible_with_click_recorder(self):
        for field, value in (
            ("image", "../map.pgm"),
            ("image", "/map.pgm"),
            ("mode", "raw"),
            ("origin", [0, 1]),
            ("origin", [0, 1, 0.2]),
            ("resolution", 0),
            ("negate", 2),
            ("free_thresh", 0.8),
            ("resolution", float("nan")),
        ):
            self.config.write_text(yaml.safe_dump({**self.meta, field: value}), encoding="utf-8")
            with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                inspect_run(self.run_dir, False)
        self.config.write_bytes(b"!!python/tuple [1, 2]")
        with self.assertRaises(ValueError):
            inspect_run(self.run_dir, False)
        self.config.write_bytes(b"image: ../map.pgm\n" + yaml.safe_dump(self.meta).encode())
        with self.assertRaises(ValueError):
            inspect_run(self.run_dir, False)

    def test_seal_preserves_separate_start_yaw_and_source(self):
        before = deepcopy(self.raw)
        closed = make_loop(self.run_dir, self.raw)
        self.assertEqual(before, self.raw)
        self.assertEqual(closed["start"], {"x": 0, "y": 0.1, "yaw": 0.0})
        closed["start"]["yaw"] = closed["waypoints"][-1]["yaw"] = -1.123
        self.assertEqual(closed, make_loop(self.run_dir, closed))
        self.assertIsNone(validate_loop(self.run_dir, closed))
        with self.assertRaises(ValueError):
            validate_loop(self.run_dir, self.raw)

    def test_bad_route_or_map_rejected(self):
        for patch in (
            {"map_sha256": {}},
            {"frame_id": "odom"},
            {"waypoints": []},
            {"waypoints": [None, None]},
            {"waypoints": {}},
            {"start": {}},
        ):
            with self.subTest(patch=patch), self.assertRaises(ValueError):
                make_loop(self.run_dir, {**self.raw, **patch})
        closed = make_loop(self.run_dir, self.raw)
        for patch in (
            {"id": "wp_3"},
            {"x": 0.1},
            {"y": 0.25},
            {"yaw": True},
            {"yaw": float("inf")},
            {"yaw": -0.1},
        ):
            changed = deepcopy(closed)
            changed["waypoints"][-1].update(patch)
            with self.subTest(patch=patch), self.assertRaises(ValueError):
                make_loop(self.run_dir, changed)
        self.pgm.write_bytes(self.pgm.read_bytes()[:-1] + b"\x80")
        with self.assertRaises(ValueError):
            validate_loop(self.run_dir, closed)

    def test_geometry_and_order(self):
        for patch in (
            {"id": "wp_3"},
            {"x": float("nan")},
            {"y": float("inf")},
            {"x": True},
            {"x": 10**400},
            {"x": "0.8"},
            {"x": 0.12},
            {"x": 1},
            {"x": -0.01},
            {"y": 0.5},
            {"x": 0.3, "y": 0.35},
            {"x": 0.68, "y": 0.35},
            {"yaw": float("nan")},
        ):
            record = deepcopy(self.raw)
            record["waypoints"][1].update(patch)
            with self.subTest(patch=patch), self.assertRaises(ValueError):
                make_loop(self.run_dir, record)
        self.raw["waypoints"].append({"id": "wp_3", "x": 0.1, "y": 0.1})
        with self.assertRaises(ValueError):
            make_loop(self.run_dir, self.raw)


class OfflineJetsonSnapshot(unittest.TestCase):
    def test_archived_route_matches_saved_loop(self):
        code = os.environ.get("LITE3_CODE_ARCHIVE")
        if not code:
            self.skipTest("需要设置 LITE3_CODE_ARCHIVE 指向包含航点的 Jetson 归档根目录")
        root = Path(code).expanduser().resolve()
        tag = "live_g2p5trial_20261201-201328-480516611"
        run = root / "lite3_lightning_wlr722_20261130/runs" / tag
        routes = root / "lite3_nav2_20261201/waypoints" / tag
        self.assertTrue(run.is_dir(), f"LITE3_CODE_ARCHIVE 缺少建图目录 {run}")
        self.assertTrue(routes.is_dir(), f"LITE3_CODE_ARCHIVE 缺少航点目录 {routes}")
        raw = json.loads((routes / "route_20261201_202939_116285.json").read_bytes())
        loop = json.loads((routes / "loop_route_20261201_202939_116285.json").read_bytes())
        self.assertEqual(len(inspect_run(run, full=False)), 2)
        self.assertEqual(len(loop["waypoints"]), 15)
        self.assertEqual(make_loop(run, raw), loop)
        self.assertEqual(make_loop(run, loop), loop)
        if not (run / "data" / tag / "global.pcd").exists():
            with self.assertRaises((ValueError, OSError)):
                inspect_run(run)


if __name__ == "__main__":
    unittest.main()
