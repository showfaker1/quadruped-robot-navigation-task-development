"""End-to-end argument dispatch using temporary homes, no ROS, Docker or sockets."""

from contextlib import redirect_stdout, contextmanager
from pathlib import Path
from unittest.mock import patch, Mock
import io
import os
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from test_catalog import make_run
from catalog import Catalog, read, write, grid
import main
import services as s
import mission as m


def doc(name, mounts, flags=None, tail="true"):
    return {
        "Id": name + "-id",
        "Name": "/" + name,
        "State": {"Running": True},
        "Config": {
            "Image": s.SLAM_IMAGE if name in (s.REVIEW, s.LOC) else s.NAV_IMAGE,
            "Cmd": [tail],
            "Labels": {},
            "Env": ["ROS_DOMAIN_ID=191", "ROS_LOCALHOST_ONLY=1"] + (flags or []),
        },
        "Mounts": [
            {"Type": "bind", "Source": str(v), "Destination": k, "RW": False} for k, v in mounts.items()
        ],
    }


@unittest.skipUnless(sys.platform == "linux", "Linux host and file locking")
class Console(unittest.TestCase):
    def setUp(self):
        home = tempfile.TemporaryDirectory()
        self.addCleanup(home.cleanup)
        self.home = Path(home.name)
        w = main.Workspace(self.home)
        with redirect_stdout(io.StringIO()):
            w.setup()
        self.cat = c = Catalog(self.home, w.state, w)
        c.nav.mkdir()
        self.svc = svc = s.Services(c)
        self.version = svc.versions / s.FIXED
        self.run_dir, self.route = make_run(c.runs, 1)
        self.other, rb = make_run(c.runs, 2)
        c.register("A", self.run_dir, {"patrol01": self.route})
        c.register("B", self.other, {"patrol01": rb}, activate=False)
        self.original = self.run_dir
        self.run_dir = c.get("A")
        self.stubs = {
            s.LOC: doc(s.LOC, {"/map": grid(self.run_dir), "/lightning": c.light}),
            s.REVIEW: doc(s.REVIEW, {"/review": svc.review}, ["USE_VALIDATED_MAP_POSE=true"]),
            s.OBST: doc(s.OBST, {"/work/obstacle_cloud_cpp": svc.obst / "build/obstacle_cloud_cpp"}),
            s.NAV: doc(
                s.NAV,
                {"/nav_runtime": self.version / "runtime", "/maps": grid(self.run_dir)},
                ["LITE3_NAV_MODE=live"],
                "exec ros2 launch /nav_runtime/nav2_runtime.launch.py",
            ),
        }
        self.docs = {}
        self.docker = self.stub("services.capture", side_effect=AssertionError("unmocked docker"))
        self.proc = self.stub("subprocess.run", side_effect=AssertionError("unmocked subprocess"))
        self.start = self.stub("subprocess.Popen", side_effect=AssertionError("unmocked launch"))
        self.stub("os.getuid", return_value=1000)
        self.stub("pathlib.Path.home", return_value=self.home)
        for plugin in ["main", "services", "mission"]:
            self.stub(plugin + ".containers", side_effect=lambda: self.docs.copy())
        self.stub("mission.check_profile")
        self.stub("services.check_profile")
        self.out = io.StringIO()

    def stub(self, key, **opts):
        p = patch(key, **opts)
        self.addCleanup(p.stop)
        return p.start()

    def cli(self, *args):
        with redirect_stdout(self.out):
            main.main(args)

    def test_init_switch_and_return(self):
        self.stub("catalog.Catalog.lab", return_value=(self.original, self.route))
        self.cli("init")
        self.cli("map", "use", "B")
        self.assertEqual(self.cat.current(), "B")
        self.cli("map", "back")
        self.assertEqual(self.cat.current(), "lab01")
        self.cli("route", "list")
        self.cli("map", "list")
        self.cli("status", "--fast")
        self.assertIn("patrol01", self.out.getvalue())
        self.proc.assert_not_called()
        self.start.assert_not_called()

    def test_no_map_switch_with_busy_service_or_mapping(self):
        for key in (*s.STACK, s.BRIDGE, s.MAPPING):
            self.docs = {key: doc(key, {})}
            with self.assertRaises(ValueError):
                self.cli("map", "use", "B")
        self.assertEqual(self.cat.current(), "A")

    def test_import_route_new_map_and_backup(self):
        folder = self.cat.nav / "waypoints" / self.run_dir.name
        folder.mkdir(parents=True)
        write(folder / "old.json", self.route)
        self.cli("route", "add", "z", "old.json")
        dest = self.home / "lab.zip"
        self.cli("map", "pack", "-o", str(dest))
        self.cli("map", "unpack", str(dest), "-n", "lab2", "-b")
        self.assertEqual(self.cat.current(), "A")
        self.cli("map", "use", "lab2")
        self.assertEqual(self.cat.route()[0].stem, "z")
        self.cli("route", "use", "patrol01")
        self.assertEqual(self.cat.route()[0].stem, "patrol01")

    def test_dangling_selected_blocks_switch(self):
        (self.cat.folder("B") / "routes/patrol01.json").unlink()
        with self.assertRaises(ValueError):
            self.cli("map", "use", "B")
        self.assertEqual(self.cat.current(), "A")

    def test_localize_and_show_real_map_not_legacy_octomap(self):
        self.stub("services.os.getenv", return_value=":10")
        starts = []

        def background(cmd, name):
            starts.append(cmd)
            return Mock(), self.home / "log"

        def appeared(key, proc, log, run):
            if key == s.LOC:
                self.docs[s.LOC] = self.stubs[s.LOC]

        self.stub("services.Services.background", side_effect=background)
        self.stub("services.Services.wait", side_effect=appeared)

        def observer(*cmd, **options):
            self.assertEqual(cmd[-1], "--matched")
            self.docs[s.REVIEW] = self.stubs[s.REVIEW]
            return self.docs[s.REVIEW]["Id"]

        self.docker.side_effect = observer
        self.cli("localization")
        self.assertEqual(starts[0][-2:], ["--nav", self.run_dir])
        self.assertEqual(starts[1][-3:-1], ["--show-route", self.run_dir])
        self.assertEqual(read(starts[1][-1])["waypoints"], self.route["waypoints"][:-1])
        self.assertNotIn(s.BRIDGE, self.docs)
        self.assertIn(s.REVIEW, self.docs)

    def test_preparing_rechecks_id_replacement(self):
        self.docs = self.stubs.copy()
        self.stub("mission.preflight", return_value="ok")
        self.stub("sys.stdin.isatty", return_value=True)
        self.stub("builtins.input", return_value="RUN")

        @contextmanager
        def replacement(folder):
            self.docs["l3-fullbag"] = doc("l3-fullbag", {})
            self.docs[s.REVIEW]["Id"] = "new-id"
            yield Mock(cid="l3-fullbag-id")

        self.stub("mission.record", side_effect=replacement)
        with self.assertRaisesRegex(ValueError, "变动"):
            self.cli("nav", "run", "patrol01")
        self.start.assert_not_called()

    def test_default_profile_is_read_only_and_pinned(self):
        verify = self.stub("main.check_profile", return_value=15)
        self.cli("nav", "default")
        verify.assert_called_once_with(self.svc.versions / "20261214_continuous_fa4e90dc")
        self.assertIn("15 个运行文件", self.out.getvalue())
        self.docker.assert_not_called()
        self.proc.assert_not_called()
        self.start.assert_not_called()

    def test_default_does_not_inherit_dynamic_selection(self):
        self.assertEqual(s.navigation_profile(True), s.DYNAMIC)
        self.assertEqual(s.navigation_profile(), "20261214_continuous_fa4e90dc")
        self.assertEqual(s.navigation_profile(False), s.FIXED)

    def test_prepare_twice_no_velocity(self):
        self.docs = {s.LOC: self.stubs[s.LOC]}
        self.stub("time.sleep")
        keys = iter([s.REVIEW, s.OBST, s.NAV])
        calls = []

        def invoke(*cmd, **kw):
            key = next(keys)
            calls.append([str(p) for p in cmd])
            self.docs[key] = self.stubs[key]
            return self.docs[key]["Id"]

        self.docker.side_effect = invoke
        self.cli("nav", "start")
        self.cli("nav", "start")
        self.assertEqual(len(calls), 3)
        self.assertEqual(calls[0][-1], "--matched")
        self.assertEqual(calls[1][-1], "--front-180")
        self.assertIn(str(grid(self.run_dir)), str(calls[2]))
        self.assertIn("20261214_continuous_fa4e90dc/runtime,dst=/nav_runtime,readonly", str(calls[2]))
        self.assertNotIn("dynamic.launch.py", str(calls[2]))
        self.assertNotIn(s.BRIDGE, str(calls))
        self.assertNotIn("execute-vendor-mode", str(calls))
        self.assertEqual(set(read(self.svc.owner)), {s.REVIEW, s.OBST, s.NAV})

    def test_prepare_dynamic_requires_explicit_selection(self):
        self.docs = self.stubs.copy()
        with self.assertRaises(ValueError):
            self.cli("nav", "start", "--dynamic")
        cmd = s.nav_command(self.svc.versions / s.DYNAMIC, self.run_dir)
        self.assertIn("/dynamic.launch.py", str(cmd))
        self.assertNotIn("/dynamic.launch.py", str(s.nav_command(self.version, self.run_dir)))

    def test_foreign_version_or_360_cloud_or_changed_map_block(self):
        for key, target in (
            (s.LOC, "/map"),
            (s.REVIEW, "/review"),
            (s.NAV, "/maps"),
            (s.OBST, "/work/obstacle_cloud_cpp"),
        ):
            self.docs = self.stubs.copy()
            self.docs[key] = doc(key, {target: "/wrong"})
            with self.assertRaises(ValueError):
                self.cli("nav", "check")
        self.docs = self.stubs.copy()
        self.docs[s.OBST]["Config"]["Cmd"] = ["false"]
        with self.assertRaises(ValueError):
            self.cli("nav", "check")
        self.docs[s.OBST]["Config"]["Cmd"] = ["true"]
        (grid(self.run_dir) / "0.pcd").write_bytes(b"changes")
        with self.assertRaises(ValueError):
            self.cli("nav", "check")
        self.proc.assert_not_called()

    def test_stale_display_rejected(self):
        self.docs = self.stubs.copy()
        shown = self.home / "display.json"
        write(shown, dict(self.route, waypoints=[]))
        self.docs["display"] = doc(
            "display",
            {"/saved": self.run_dir, "/waypoints.rviz": "/etc/rviz", "/shown_route.json": shown},
        )
        with self.assertRaisesRegex(ValueError, "显示的路线"):
            self.cli("nav", "check")
        self.proc.assert_not_called()

    def test_check_is_readonly_and_rejects_unready_body(self):
        self.docs = self.stubs.copy()
        self.proc.side_effect = None
        self.proc.return_value = Mock(stdout="各段规划完成。\n运动主机状态 (1, 0, 0)", returncode=0)
        with self.assertRaisesRegex(ValueError, "状态 6"):
            self.cli("nav", "check")
        self.proc.return_value.stdout = "各段规划完成。\n运动主机状态 (6, 0, 0)"
        self.cli("nav", "check")
        self.assertIn("--check", self.proc.call_args.args[0])
        self.assertNotIn("--execute-vendor-mode", self.proc.call_args.args[0])
        self.assertEqual(self.proc.call_args.kwargs["env"]["LITE3_NAV_RUN"], str(self.run_dir))
        self.start.assert_not_called()

    def test_no_confirmation_no_record_or_execution(self):
        self.docs = self.stubs.copy()
        self.stub("mission.preflight", return_value="ok")
        self.stub("sys.stdin.isatty", return_value=True)
        self.stub("builtins.input", return_value="")
        rec = self.stub("mission.record")
        with self.assertRaisesRegex(ValueError, "取消"):
            self.cli("nav", "run", "patrol01")
        self.assertFalse(self.svc.task.exists())
        rec.assert_not_called()
        self.start.assert_not_called()

    def test_task_starts_only_with_verified_recording(self):
        self.docs = self.stubs.copy()
        self.stub("mission.preflight", return_value="ok")
        self.stub("sys.stdin.isatty", return_value=True)
        self.stub("builtins.input", return_value="RUN")
        bag = Mock(cid="l3-fullbag-id", reason="模拟录包故障")

        @contextmanager
        def recording(folder):
            self.docs["l3-fullbag"] = doc("l3-fullbag", {})
            try:
                yield bag
            finally:
                del self.docs["l3-fullbag"]

        self.stub("mission.record", side_effect=recording)
        bag.healthy.return_value = False
        with self.assertRaisesRegex(ValueError, "模拟录包故障"):
            self.cli("nav", "run", "patrol01")
        self.start.assert_not_called()
        bag.healthy.return_value = True
        self.start.side_effect = None
        process = Mock(returncode=0)
        process.poll.return_value = 0
        self.start.return_value = process
        self.cli("nav", "run", "patrol01", "--resume", "2")
        cmd = self.start.call_args.args[0]
        self.assertIn("--execute-vendor-mode", cmd)
        self.assertEqual(cmd[-1], "wp_2")
        self.assertEqual(read(cmd[3]), self.route)
        self.assertTrue(read(cmd[3].parent / "result.json")["success"])
        self.assertFalse(self.svc.task.exists())

    def test_replaced_bridge_untouched(self):
        stop_docker = self.stub("mission.capture")
        task = self.home / "session"
        obj = doc(s.BRIDGE, {"/work": self.version / "runtime"})
        self.docs = {s.BRIDGE: obj}
        m.halt(self.version, task)
        stop_docker.assert_not_called()
        obj["Config"]["Labels"]["org.lite3.session"] = task.name
        m.halt(self.version, task)
        self.assertEqual(stop_docker.call_args.args[-1], obj["Id"])

    def test_stop_works_while_locked(self):
        key = "20261215-153000-aaaaaaaa"
        task = {"version": s.FIXED, "session": key}
        folder = self.svc.records / key
        write(folder / "mission.json", task)
        write(self.svc.task, task)
        with m.exclusive(self.cat):
            self.cli("nav", "stop")
            self.assertTrue((folder / "cancel").exists())
            self.assertTrue(self.svc.task.exists())
        self.cli("nav", "stop")
        self.assertFalse(self.svc.task.exists())

    def test_down_preserves_foreign_or_replaced_services(self):
        self.docs = self.stubs.copy()
        write(self.svc.owner, {s.LOC: "other", s.REVIEW: self.docs[s.REVIEW]["Id"]})
        self.docker.side_effect = None
        self.cli("down")
        self.docker.assert_called_once()
        self.assertEqual(self.docker.call_args.args[-1], self.docs[s.REVIEW]["Id"])
