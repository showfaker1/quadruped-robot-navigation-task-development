from pathlib import Path
from unittest.mock import patch
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from doctor import sandbox


@unittest.skipUnless(sys.platform == "linux", "Jetson mount policy")
class DryChecks(unittest.TestCase):
    def test_no_access_to_host_network_devices_or_writable_project(self):
        with tempfile.TemporaryDirectory() as d, patch("doctor.subprocess.run") as run:
            sandbox("existing", {"/maps": Path(d)}, "echo ready")
            args = run.call_args.args[0]
            self.assertIn("type=bind,src=" + str(Path(d).resolve()) + ",dst=/maps,readonly", args)
            for option in ("--read-only", "--pull=never", "NVIDIA_VISIBLE_DEVICES=void"):
                self.assertIn(option, args)
            self.assertEqual(args[args.index("--network") + 1], "none")
            for flag in ("--privileged", "--device", "host"):
                self.assertNotIn(flag, args)

    def test_missing_sources_block_before_docker(self):
        with tempfile.TemporaryDirectory() as d, patch("doctor.subprocess.run") as run:
            with self.assertRaises(ValueError):
                sandbox("existing", {"/maps": Path(d) / "missing"}, "true")
            run.assert_not_called()
