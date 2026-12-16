from contextlib import redirect_stdout
from pathlib import Path
import io
import os
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import workspace as ws
from services import occupied


@unittest.skipUnless(sys.platform == "linux", "uses Linux symlinks and Bash")
class ExistingBoard(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.home = Path(d.name)
        self.hub = self.home / "lite3_projects_hub"
        self.link = self.hub / "05_navigation/nav2_humble"
        self.link.parent.mkdir(parents=True)
        self.real = self.home / "deployed-nav"
        self.real.mkdir()
        self.link.symlink_to(self.real)
        self.w = ws.Workspace(self.home)

    def test_use_existing_hub_without_second_copy(self):
        with redirect_stdout(io.StringIO()):
            self.w.setup()
            self.w.setup()
        self.assertEqual(self.w.nav, self.real)
        self.assertEqual(self.w.versions, self.real / "candidates")
        self.assertEqual(self.w.maps, self.hub / "07_maps/catalog")
        self.assertFalse((self.home / "lite3").exists())
        self.assertEqual(list(self.real.iterdir()), [])
        self.assertTrue(self.link.is_symlink())

    def test_rebound_source_is_not_silently_used(self):
        with redirect_stdout(io.StringIO()):
            self.w.setup()
        self.link.unlink()
        self.link.symlink_to(self.home / "new")
        with self.assertRaises(ValueError):
            ws.Workspace(self.home)

    def test_ignore_only_definitely_finished_old_recorder(self):
        for state, busy in (
            (dict(Running=False, Status="exited"), False),
            (dict(Running=True, Status="running"), True),
            (dict(Running=True, Status="paused"), True),
            (dict(Running=False, Status="restarting"), True),
            ({}, True),
        ):
            doc = dict(State=state, Config={})
            self.assertEqual(bool(occupied({"lite3-nav-fullbag": doc})), busy)
            self.assertTrue(occupied({"l3-fullbag": doc}))

    def test_inspector_plan_and_no_build(self):
        script = ws.APP / "docker/inspect_existing.sh"
        subprocess.run(["bash", "-n", str(script)], check=True)
        plan = subprocess.check_output(["bash", str(script), "--plan"], text=True)
        for tag in (ws.BASE_IMAGE, ws.SLAM_IMAGE, ws.NAV_IMAGE, ws.GUI_IMAGE):
            self.assertIn(tag, plan)
        with self.assertRaises(ValueError):
            self.w.images("build")
        self.assertNotIn("docker build", script.read_text())
        self.assertIn("--network none", script.read_text())
        self.assertIn("--pull=never", script.read_text())
