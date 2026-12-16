"""Local-only tests. All subprocess creation is mocked."""

import hashlib
import json
from contextlib import closing
from pathlib import Path
import sqlite3
import subprocess
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import recorder

CONNECT = sqlite3.connect
CID = "a" * 64


class FakeDocker:
    def __init__(self, folder):
        self.bag = folder / "bag"
        self.first = self.bag / "bag_0.db3"
        self.commands = []
        self.clock = 0
        self.free = 10**9
        self.cid = CID
        self.state = "none"
        self.subscribed = set(recorder.REQUIRED)
        self.messages = sorted(recorder.REQUIRED)
        self.growing = True
        self.count_error = 0

    def wait(self, seconds):
        self.clock += seconds

    def read_sqlite(self, path, **kwargs):
        assert self.state in ("exited", "removed")
        assert path.endswith("?mode=ro&immutable=1")
        return CONNECT(path, **kwargs)

    def close_bag(self):
        # Simulate rosbag2 finishing two split volumes, with per-volume IDs.
        for i, names in enumerate([self.messages[::2], self.messages[1::2]]):
            db = self.bag / f"bag_{i}.db3"
            db.write_bytes(b"")
            with closing(CONNECT(db)) as writer:
                writer.execute("CREATE TABLE topics (id INTEGER PRIMARY KEY, name TEXT)")
                writer.execute("CREATE TABLE messages (topic_id INTEGER)")
                writer.executemany("INSERT INTO topics VALUES (?, ?)", enumerate(names, 1))
                writer.execute("INSERT INTO messages SELECT id FROM topics")
                writer.commit()
        (self.bag / "metadata.yaml").write_text(
            "rosbag2_bagfile_information:\n"
            f"  message_count: {len(self.messages) + self.count_error}\n"
            "  files:\n    - path: bag_0.db3\n      message_count: 4\n",
            encoding="utf-8",
        )

    def run(self, argv, **kwargs):
        assert argv[0] == "docker" and kwargs["timeout"] > 0
        op = argv[1]
        self.commands.append(argv)
        if op not in ("ps", "create"):
            assert argv[-1] == CID, "Only the immutable container ID may be used"
        result = ""
        if op == "ps":
            assert argv[-1] == "name=^/l3-fullbag$"
            if self.state != "none":
                result = "previous"
        elif op == "create":
            self.state = "created"
            result = CID
        elif op == "start":
            self.state = "running"
            self.bag.mkdir()
            self.first.write_bytes(b"mock")
        elif op == "logs":
            result = "\n".join(f"[INFO] Subscribed to topic '{s}'" for s in self.subscribed)
            if self.growing and self.state == "running":
                with self.first.open("ab") as writer:
                    writer.write(b".")
        elif op == "inspect":
            result = f"{self.cid} /l3-fullbag {self.state} 0"
        elif op == "stop":
            assert self.state == "running"
            self.state = "exited"
            self.close_bag()
        elif op == "rm":
            assert self.state in ("exited", "created")
            self.state = "removed"
        else:
            raise AssertionError(f"unexpected command {argv}")
        return subprocess.CompletedProcess(argv, 0, result)


class RecorderTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name) / "run 01"
        self.fake = fake = FakeDocker(self.folder)
        for obj, attr, value in [
            (recorder.subprocess, "run", fake.run),
            (recorder, "_user", lambda: "1000:1000"),
            (recorder, "sleep", fake.wait),
            (recorder, "monotonic", lambda: fake.clock),
            (recorder.shutil, "disk_usage", lambda _: SimpleNamespace(free=fake.free)),
            (recorder.sqlite3, "connect", fake.read_sqlite),
        ]:
            mock = patch.object(obj, attr, value)
            mock.start()
            self.addCleanup(mock.stop)

    def evidence(self):
        return json.loads((self.folder / "recording.json").read_text(encoding="utf-8"))

    def test_happy_path(self):
        with recorder.record(self.folder) as rec:
            self.assertTrue(rec.healthy())
            self.assertFalse((self.folder / "recording.json").exists())
            argv = self.fake.commands[1]
            for key, value in [
                ("--name", "l3-fullbag"),
                ("--network", "host"),
                ("--ipc", "host"),
                ("--stop-signal", "SIGINT"),
                ("--user", "1000:1000"),
                ("--mount", f"type=bind,src={self.folder.resolve()},dst=/data"),
                ("-o", "/data/bag"),
            ]:
                self.assertEqual(argv[argv.index(key) + 1], value)
            for flag in (
                "--read-only",
                "ROS_DOMAIN_ID=191",
                "ROS_LOCALHOST_ONLY=1",
                "lite3-nav2:from-zero-20261201",
                "/lite3_nav/global_obstacles",
                "/lite3_nav/global_costmap/costmap_raw",
            ):
                self.assertIn(flag, argv)
            self.assertEqual(len(set(argv[-22:])), 22)
            self.assertTrue(recorder.REQUIRED.issubset(argv[-22:]))
        self.assertEqual(self.fake.state, "removed")
        report = self.evidence()
        self.assertTrue(report["verified"])
        self.assertEqual(report["volumes"], 2)
        self.assertEqual(report["messages"], len(recorder.REQUIRED))
        self.assertIn("leg_odom", (self.folder / "recorder.log").read_text())
        sums = (self.folder / "bag.sha256").read_text().splitlines()
        self.assertEqual(len(sums), 3)
        for line in sums:
            digest, name = line.split("  ")
            self.assertEqual(digest, hashlib.sha256((self.folder / name).read_bytes()).hexdigest())

    def test_collision_never_reuses_or_removes_foreign_container(self):
        self.fake.state = "exited"
        with self.assertRaisesRegex(RuntimeError, "已存在"), recorder.record(self.folder):
            self.fail("conflicting name")
        self.assertEqual([cmd[1] for cmd in self.fake.commands], ["ps"])

    def test_existing_evidence_is_preserved(self):
        self.folder.mkdir()
        log = self.folder / "recorder.log"
        log.write_text("existing")
        with self.assertRaisesRegex(RuntimeError, "已存在"), recorder.record(self.folder):
            self.fail("existing evidence")
        self.assertEqual(log.read_text(), "existing")
        self.assertFalse(self.fake.commands)

    def test_missing_subscription_rejects_before_yield(self):
        self.fake.subscribed.remove("/nav_readonly/map_anchor")
        with self.assertRaisesRegex(RuntimeError, "map_anchor"), recorder.record(self.folder):
            self.fail("missing subscription")
        self.assertEqual(self.fake.state, "removed")

    def test_no_initial_growth(self):
        self.fake.growing = False
        with self.assertRaisesRegex(RuntimeError, "增长"), recorder.record(self.folder):
            self.fail("no writes")
        self.assertEqual(self.fake.state, "removed")

    def test_no_later_growth_latches_unhealthy(self):
        with recorder.record(self.folder) as rec:
            self.assertTrue(rec.healthy())
            self.fake.wait(9)
            self.assertFalse(rec.healthy())
            self.assertIn("增长", rec.reason)
            self.assertFalse(rec.healthy())
        self.assertEqual(self.evidence()["health_error"], rec.reason)

    def test_low_disk_before_start(self):
        self.fake.free = 100
        with self.assertRaisesRegex(RuntimeError, "空间"), recorder.record(self.folder):
            self.fail("disk low")
        self.assertEqual(self.fake.state, "none")

    def test_low_disk_during_supervision(self):
        with recorder.record(self.folder) as rec:
            self.fake.free = 100
            self.assertFalse(rec.healthy())
            self.assertIn("空间", rec.reason)

    def test_collision_during_recording_does_not_touch_replacement(self):
        with self.assertRaisesRegex(RuntimeError, "ID"), recorder.record(self.folder) as rec:
            self.fake.cid = "f" * 64
            self.assertFalse(rec.healthy())
        self.assertFalse(any(cmd[1] in ("rm", "stop") for cmd in self.fake.commands))
        self.assertFalse(self.evidence()["verified"])

    def test_keyboard_interrupt_still_stops_owned_container(self):
        with self.assertRaises(KeyboardInterrupt), recorder.record(self.folder):
            raise KeyboardInterrupt()
        self.assertEqual(self.fake.state, "removed")
        self.assertTrue(self.evidence()["verified"])

    def test_corrupt_metadata(self):
        self.fake.count_error = 1
        with self.assertRaisesRegex(RuntimeError, "消息数"), recorder.record(self.folder):
            pass
        self.assertFalse(self.evidence()["verified"])
        self.assertFalse((self.folder / "bag.sha256").exists())

    def test_subscribed_topic_without_messages(self):
        self.fake.messages.remove("/lite3_nav/obstacle_cloud")
        with self.assertRaisesRegex(RuntimeError, "obstacle_cloud"), recorder.record(self.folder):
            pass
        self.assertFalse(self.evidence()["verified"])
