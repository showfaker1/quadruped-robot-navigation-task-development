"""Local-only archive tests using a tiny synthetic Lightning-LM run."""

import hashlib
import json
from pathlib import Path
import stat
import sys
import tempfile
import unittest
from unittest.mock import patch
import warnings
from zipfile import ZipFile, ZipInfo

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import mapdata
import portable


class PortableTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.out = self.root / "runs"
        self.zip = self.root / "备份.zip"
        self.run = self.root / "live_g2p5trial_20261201-201328-480516611"
        folder = self.run / "data" / self.run.name
        folder.mkdir(parents=True)
        (self.run / "lightning-live.yaml").write_text(
            f"system:\n  map_path: ./data/{self.run.name}\n", encoding="utf-8"
        )
        (self.run / "data" / "path_20261201_201328.txt").write_bytes(b"0 0 0 0 0 0 0 1\n")
        (folder / "index.txt").write_text(
            f"0 0 0\n0 0 0 ./data/{self.run.name}//0.pcd\n# functional points\n",
            encoding="utf-8",
            newline="\n",
        )
        for filename in ("0.pcd", "global.pcd"):
            (folder / filename).write_bytes(
                b"VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                b"WIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA ascii\n0 0 0\n"
            )
        (folder / "map.pgm").write_bytes(b"P5\n4 4\n255\n" + b"\xff" * 16)
        (folder / "map.yaml").write_bytes(
            b"image: map.pgm\nmode: trinary\nresolution: 1.0\norigin: [0, 0, 0]\n"
            b"negate: 0\nfree_thresh: 0.25\noccupied_thresh: 0.65\n"
        )
        (self.run / "secret.log").write_bytes(b"must stay local")
        self.hashes = mapdata.inspect_run(self.run)
        grid_hashes = {Path(k).name: v for k, v in mapdata.inspect_run(self.run, False).items()}
        self.route = mapdata.make_loop(
            self.run,
            {
                "frame_id": "map",
                "map_sha256": grid_hashes,
                "waypoints": [{"id": "wp_1", "x": 0.5, "y": 0.5}, {"id": "wp_2", "x": 2.5, "y": 0.5}],
            },
        )
        self.routes = {"巡检-01": self.route}
        portable.pack(self.run, self.routes, self.zip, "测试地图")

    def test_roundtrip_and_no_overwrite(self):
        with ZipFile(self.zip) as z:
            expected = {"run/" + k for k in self.hashes}
            self.assertEqual(set(z.namelist()), expected | {"manifest.json", "routes/巡检-01.json"})
        with self.assertRaises(FileExistsError):
            portable.pack(self.run, {}, self.zip, "new")
        result = portable.unpack(self.zip, self.out)
        self.assertEqual(result, (self.out / self.run.name, self.routes, "测试地图"))
        self.assertEqual(mapdata.inspect_run(result[0]), self.hashes)
        self.assertEqual(portable.unpack(self.zip, self.out), result)
        track = next((result[0] / "data").glob("path_*.txt"))
        track.write_bytes(b"modified")
        with self.assertRaises(ValueError):
            portable.unpack(self.zip, self.out)
        self.assertEqual(track.read_bytes(), b"modified")

    def test_map_without_routes(self):
        other = self.root / "map-only.zip"
        portable.pack(self.run, {}, other, "map")
        self.assertEqual(portable.unpack(other, self.out)[1:], ({}, "map"))

    def test_selected_route_first_after_roundtrip(self):
        archive = self.root / "selected.zip"
        routes = {"A": self.route, "Z": dict(self.route, id="chosen")}
        portable.pack(self.run, routes, archive, "lab", selected="Z")
        _, restored, _ = portable.unpack(archive, self.out)
        self.assertEqual(list(restored), ["Z", "A"])
        self.assertEqual(restored, routes)

    def test_legacy_bundle_without_selected_field(self):
        old = self.root / "legacy.zip"
        with ZipFile(self.zip) as src, ZipFile(old, "w") as dst:
            for key in src.namelist():
                data = src.read(key)
                if key == "manifest.json":
                    doc = json.loads(data)
                    del doc["selected"]
                    data = json.dumps(doc).encode()
                dst.writestr(key, data)
        self.assertEqual(portable.unpack(old, self.out)[1:], (self.routes, "测试地图"))

    def test_reject_dangling_selected_route(self):
        bad = self.root / "missing-route.zip"
        with self.assertRaises(ValueError):
            portable.pack(self.run, self.routes, bad, "lab", selected="unknown")
        self.assertFalse(bad.exists())
        with ZipFile(self.zip) as src, ZipFile(bad, "w") as dst:
            for key in src.namelist():
                data = src.read(key)
                if key == "manifest.json":
                    data = json.dumps(dict(json.loads(data), selected="unknown")).encode()
                dst.writestr(key, data)
        self.reject(bad)

    def test_reject_bad_exports(self):
        dest = self.root / "bad.zip"
        for name, routes in (
            ("../x", {}),
            ("a" * 49, {}),
            ("lab", {"../x": self.route}),
            ("active", {}),
            ("lab", {"previous": self.route}),
            ("lab", {"r": {}}),
            ("lab", {"r": self.route, "R": self.route}),
        ):
            with self.subTest(name=name), self.assertRaises(ValueError):
                portable.pack(self.run, routes, dest, name)
            self.assertFalse(dest.exists())
        with patch.object(portable, "inspect_run", return_value={k: "0" * 64 for k in self.hashes}):
            with self.assertRaises(ValueError):
                portable.pack(self.run, {}, dest, "changed")
        self.assertFalse(dest.exists())

    def reject(self, archive):
        with self.assertRaises((ValueError, OSError)):
            portable.unpack(archive, self.out)
        self.assertFalse(self.out.exists() and any(self.out.iterdir()))

    def test_reject_malformed_or_oversize(self):
        truncated = self.root / "truncated.zip"
        truncated.write_bytes(self.zip.read_bytes()[:-40])
        self.reject(truncated)
        with patch.object(portable, "MAX_TOTAL", 128):
            self.reject(self.zip)

    def test_reject_linked_output_directory(self):
        external = self.root / "external"
        external.mkdir()
        link = self.root / "link"
        try:
            link.symlink_to(external, target_is_directory=True)
        except OSError as exc:
            self.skipTest(str(exc))
        with self.assertRaises(ValueError):
            portable.unpack(self.zip, link / "runs")
        with self.assertRaises(ValueError):
            portable.pack(self.run, {}, link / "copy.zip", "other")
        self.assertEqual(list(external.iterdir()), [])

    def test_reject_duplicates_links_and_traversal(self):
        invalid = self.root / "invalid.zip"
        key = "run/lightning-live.yaml"
        for bad in ("../escaped", "run/data/../../escaped", "run/exec.sh", r"run\..\x", key):
            with self.subTest(bad=bad), warnings.catch_warnings():
                warnings.filterwarnings("ignore", message="Duplicate name")
                invalid.write_bytes(self.zip.read_bytes())
                with ZipFile(invalid, "a") as z:
                    z.writestr(bad, b"x")
                self.reject(invalid)
        with ZipFile(self.zip) as src, ZipFile(invalid, "w") as dst:
            for path in src.namelist():
                info = ZipInfo(path)
                if path == key:
                    info.create_system = 3
                    info.external_attr = (stat.S_IFLNK | 0o777) << 16
                dst.writestr(info, src.read(path))
        self.reject(invalid)
        self.assertFalse((self.root / "escaped").exists())

    def test_reject_tampered_data_and_invalid_content_even_with_new_digest(self):
        bad = self.root / "changed.zip"
        changed = dict(self.route, frame_id="odom")
        for key, payload, rehash in (
            ("routes/巡检-01.json", b"{}", False),
            ("routes/巡检-01.json", json.dumps(changed).encode(), True),
            ("routes/巡检-01.json", b'{"a":1,"a":2}', True),
            (f"run/data/{self.run.name}/map.pgm", b"broken", False),
            (f"run/data/{self.run.name}/map.pgm", b"broken", True),
            (f"run/data/{self.run.name}/77.pcd", b"unused tile", True),
            ("run/data/z.py", b"unlisted", True),
        ):
            with self.subTest(key=key, rehash=rehash):
                with ZipFile(self.zip) as src:
                    data = {k: src.read(k) for k in src.namelist()}
                data[key] = payload
                if rehash:
                    manifest = json.loads(data["manifest.json"])
                    manifest["files"][key] = hashlib.sha256(payload).hexdigest()
                    data["manifest.json"] = json.dumps(manifest).encode()
                with ZipFile(bad, "w") as dst:
                    for path, raw in data.items():
                        dst.writestr(path, raw)
                self.reject(bad)


if __name__ == "__main__":
    unittest.main()
