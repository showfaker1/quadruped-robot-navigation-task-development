"""Optional check using the original board archives. All writes go to disposable homes."""

import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from contextlib import redirect_stdout
import io

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from catalog import Catalog, LAB, read
from workspace import Workspace
from portable import pack
from mapdata import inspect_run
from cloudcheck import check_clouds

OTHER = "live_g2p5trial_20261201-103618-192058745"


@unittest.skipUnless(sys.platform == "linux", "原始归档迁移测试需要 Linux")
class OfflineHandoff(unittest.TestCase):
    def test_real_maps_reimport_without_old_sources_and_no_route_leak(self):
        full = os.environ.get("LITE3_FULL_ARCHIVE")
        code = os.environ.get("LITE3_CODE_ARCHIVE")
        if not full or not code:
            self.skipTest("需要同时设置 LITE3_FULL_ARCHIVE 和 LITE3_CODE_ARCHIVE")
        source = Path(full).expanduser().resolve()
        recent = Path(code).expanduser().resolve()
        self.assertTrue(source.is_dir(), f"LITE3_FULL_ARCHIVE 目录不存在 {source}")
        self.assertTrue(recent.is_dir(), f"LITE3_CODE_ARCHIVE 目录不存在 {recent}")
        with TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            folder = Path(tmp)
            a = Workspace(folder / "a")
            a.setup(source)
            origins = Catalog(a.home, a.state, a)
            origins.init_lab()
            rec = Catalog(recent, folder / "scratch")
            other_run, other_route = rec.lab(False)
            self.assertEqual(other_route, origins.route()[1])
            self.assertEqual(inspect_run(other_run, False), inspect_run(origins.get(), False))
            self.assertEqual(check_clouds(origins.get()), {"global.pcd": 55789, "0.pcd": 55788})
            origins.register("second", origins.import_run(OTHER))
            self.assertEqual(origins.routes(), [])
            self.assertNotEqual(origins.get().name, LAB)
            with self.assertRaises(ValueError):
                origins.add_route("wrong", other_route)
            origins.switch(origins.current("previous"))
            self.assertEqual(origins.route()[0].stem, "patrol01")
            self.assertEqual(origins.get().name, LAB)
            archive = folder / "first.zip"
            pack(origins.get(), {"patrol01": origins.route()[1]}, archive, "lab01")
            b = Workspace(folder / "b")
            b.home.mkdir()
            b.setup()
            imported = Catalog(b.home, b.state, b)
            imported.register_zip(archive)
            self.assertFalse(b.light.exists())
            self.assertEqual(imported.route()[1], other_route)
            self.assertEqual(inspect_run(imported.get()), inspect_run(origins.get()))
            self.assertFalse(any(b.runs.iterdir()))
            self.assertFalse(imported.get().is_symlink())
