"""Offline G2P5 lifecycle tests. No command or Docker client is ever launched."""

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import mapping
from catalog import Catalog, grid, read


class MappingTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        self.cat = Catalog(root / "home", root / "state")
        self.script = mapping.SCRIPT
        self.run_dir = self.cat.runs / "live_g2p5trial_20261201-201328-480516611"
        self.cid = "a" * 64
        self.obj = {
            "Id": self.cid,
            "Name": "/" + mapping.LIVE,
            "State": {"Status": "running"},
            "Config": {
                "Image": mapping.IMAGE,
                "Labels": {
                    "org.lite3.lightning.mode": "fine_g2p5trial",
                    "org.lite3.lightning.run": str(self.run_dir),
                },
            },
            "Mounts": [
                {"Type": "bind", "Source": str(source), "Destination": dest, "RW": rw}
                for dest, source, rw in [
                    ("/run-data", self.run_dir, True),
                    ("/lightning", self.cat.light / mapping.TRIAL / "integration_clone", False),
                    ("/lightning/live", self.cat.light / "live", False),
                ]
            ],
        }
        self.running = False
        self.fail_start = self.fail_stop = self.fail_ps = False
        self.stops = []
        # Cover both child-process entry points even if a test assertion fails.
        run = patch.object(mapping.subprocess, "run", side_effect=self.simulate)
        self.command = run.start()
        self.addCleanup(run.stop)
        popen = patch.object(mapping.subprocess, "Popen")
        self.viewer = popen.start()
        self.addCleanup(popen.stop)
        messages = patch.object(mapping, "print", create=True)
        messages.start()
        self.addCleanup(messages.stop)

    def simulate(self, args, **kw):
        rc, out, err = 0, "", ""
        if args[:2] == ["bash", str(self.script)]:
            if self.fail_start:
                kw["stdout"].write(b"UDP 3001 busy\n")
                rc = 1
            else:
                self.run_dir.mkdir(parents=True)
                kw["stdout"].write(f"{self.cid}\n本次日志和地图目录 {self.run_dir}\n".encode())
                self.running = True
        elif args[:2] == ["docker", "ps"]:
            if self.fail_ps:
                rc, err = 1, "daemon unavailable"
            elif self.running:
                out = f"{self.obj['Id']} {self.obj['Name'][1:]}\n"
        elif args == ["docker", "inspect", "--type", "container", self.cid]:
            out = json.dumps([self.obj])
        elif args[:2] == ["docker", "stop"]:
            self.stops.append(args)
            if self.fail_stop:
                rc, err = 1, "stop failed"
            else:
                self.running = False
        else:
            self.fail(f"unexpected command {args}")
        return subprocess.CompletedProcess(args, rc, out, err)

    def test_start_arguments_and_receipt(self):
        mapping.start(self.cat, "实验室", True, True)
        self.assertEqual(
            self.command.call_args_list[0].args[0],
            [
                "bash",
                str(self.script),
                "--lidar-height",
                "0.497",
                "--height-source",
                "user_measured_497mm_standing",
                "--min-height",
                "0.10",
                "--max-height",
                "1.20",
            ],
        )
        receipt = read(self.cat.pending)
        self.assertEqual(
            (receipt["cid"], receipt["tag"], receipt["name"]), (self.cid, self.run_dir.name, "实验室")
        )
        self.assertTrue(receipt["no_activate"])
        self.viewer.assert_not_called()
        with self.assertRaises(ValueError):
            mapping.start(self.cat, "duplicate", True, False)

    def test_preflight_rejection_does_not_launch(self):
        for name, height in (("../test", 0.497), ("active", 0.497), ("demo", 0), ("demo", float("nan"))):
            with self.subTest(name=name, height=height), self.assertRaises(ValueError):
                mapping.start(self.cat, name, True, False, height)
        self.command.assert_not_called()

    def test_launch_failure_no_container_allows_retry(self):
        self.fail_start = True
        with self.assertRaisesRegex(RuntimeError, "UDP 3001"):
            mapping.start(self.cat, "demo", True, False)
        self.assertFalse(self.cat.pending.exists())
        self.fail_start = False
        with patch.dict(mapping.os.environ, DISPLAY=":1"):
            mapping.start(self.cat, "demo", False, False, 0.52)
        self.assertIn("0.52", self.command.call_args_list[-2].args[0])
        self.viewer.assert_called_once()
        self.assertEqual(self.viewer.call_args.args[0][1], str(mapping.LAUNCH / "mapping_view.sh"))

    def test_reopening_view_preserves_previous_logs_and_mapping_session(self):
        mapping.start(self.cat, "demo", True, False)
        session = read(self.cat.pending)
        legacy = self.run_dir / "mapping-rviz.log"
        legacy.write_bytes(b"old log")
        self.viewer.side_effect = [OSError("X11 unavailable"), None]
        with patch.dict(mapping.os.environ, DISPLAY=":1"):
            mapping._viewer(self.cat, self.run_dir)
            first = Path(self.viewer.call_args.kwargs["stdout"].name)
            first.write_bytes(b"first view")
            mapping._viewer(self.cat, self.run_dir)
        self.assertEqual(self.viewer.call_count, 2)
        second = Path(self.viewer.call_args.kwargs["stdout"].name)
        self.assertNotEqual(first, second)
        self.assertEqual(second.parent, self.run_dir)
        self.assertTrue(second.is_file())
        self.assertEqual(first.read_bytes(), b"first view")
        self.assertEqual(legacy.read_bytes(), b"old log")
        self.assertEqual(read(self.cat.pending), session)
        self.assertFalse(self.stops)

    def test_docker_error_or_identity_mismatch_never_stops(self):
        mapping.start(self.cat, "demo", True, False)
        self.fail_ps = True
        for operation in (mapping.stop, mapping.abandon):
            with self.assertRaisesRegex(RuntimeError, "daemon unavailable"):
                operation(self.cat)
        with patch.object(
            mapping.subprocess, "run", side_effect=subprocess.TimeoutExpired("docker", 15)
        ):
            with self.assertRaisesRegex(RuntimeError, "超时"):
                mapping.stop(self.cat)
        self.fail_ps = False
        for data, field, wrong in [
            (self.obj, "Id", "b" * 64),
            (self.obj, "Name", "/different"),
            (self.obj["Config"], "Image", "different"),
            (self.obj["Config"]["Labels"], "org.lite3.lightning.mode", "old"),
            (self.obj["Config"]["Labels"], "org.lite3.lightning.run", "/tmp/other"),
            (self.obj["Mounts"][0], "RW", False),
            (self.obj["Mounts"][1], "Source", "/tmp/other"),
        ]:
            with self.subTest(field=field), patch.dict(data, {field: wrong}):
                with self.assertRaises(ValueError):
                    mapping.stop(self.cat)
        self.assertFalse(self.stops)
        self.assertTrue(self.cat.pending.exists())

    def test_abandon_only_after_exit_keeps_run(self):
        mapping.start(self.cat, "demo", True, False)
        raw = self.run_dir / "lightning.log"
        raw.write_bytes(b"recovery evidence")
        with self.assertRaises(ValueError):
            mapping.abandon(self.cat)
        self.running = False
        mapping.abandon(self.cat)
        self.assertFalse(self.cat.pending.exists())
        self.assertEqual(raw.read_bytes(), b"recovery evidence")
        self.assertFalse(self.stops)

    def test_failed_stop_retry_and_incomplete_run(self):
        mapping.start(self.cat, "demo", True, False)
        self.fail_stop = True
        with self.assertRaisesRegex(RuntimeError, "stop failed"):
            mapping.stop(self.cat)
        self.assertTrue(self.cat.pending.exists())
        self.fail_stop = False
        with self.assertRaisesRegex(RuntimeError, "stop_mapping"):
            mapping.stop(self.cat)
        self.assertTrue(self.cat.pending.exists())
        self.assertFalse(self.cat.folder("demo").exists())
        self.assertEqual(self.stops, [["docker", "stop", "--time", "45", self.cid]] * 2)
        # Container has auto-removed. A retry should only attempt registration.
        with patch.object(self.cat, "register") as register:
            mapping.stop(self.cat)
            register.assert_called_once_with("demo", self.run_dir, activate=True)
        self.assertFalse(self.cat.pending.exists())
        self.assertEqual(len(self.stops), 2)

    def test_interrupted_launch_and_committed_retry(self):
        with patch.object(mapping, "_identify", side_effect=KeyboardInterrupt):
            with self.assertRaises(KeyboardInterrupt):
                mapping.start(self.cat, "demo", True, False)
        self.assertIsNone(read(self.cat.pending)["cid"])
        self.cat.folder("demo").mkdir(parents=True)
        with (
            patch.object(self.cat, "get", return_value=self.run_dir),
            patch.object(self.cat, "switch") as switch,
        ):
            mapping.stop(self.cat)
            switch.assert_called_once_with("demo")
        self.assertFalse(self.cat.pending.exists())
        self.assertEqual(len(self.stops), 1)

    def test_full_stop_register_without_activation(self):
        mapping.start(self.cat, "new", True, True)
        try:
            (self.cat.state / "probe").symlink_to(self.cat.runs, target_is_directory=True)
        except OSError as exc:
            self.skipTest(str(exc))
        folder = grid(self.run_dir)
        folder.mkdir(parents=True)
        (self.run_dir / "lightning-live.yaml").write_bytes(
            f"system:\n  map_path: ./data/{self.run_dir.name}\n".encode()
        )
        (folder / "index.txt").write_bytes(b"0 0 0\n0 0 0 0.pcd\n# functional points\n")
        (folder / "map.yaml").write_bytes(
            b"image: map.pgm\nresolution: 1\norigin: [0,0,0]\nnegate: 0\n"
            b"free_thresh: 0.25\noccupied_thresh: 0.65\n"
        )
        (folder / "map.pgm").write_bytes(b"P5\n1 1\n255\n\xfe")
        for p in (folder / "0.pcd", folder / "global.pcd", folder.parent / "path_1.txt"):
            p.write_bytes(b"stub")
        mapping.stop(self.cat)
        self.assertEqual(self.cat.get("new"), self.run_dir)
        self.assertIsNone(self.cat.current())
        self.assertFalse(self.cat.pending.exists())


if __name__ == "__main__":
    unittest.main()
