"""Exercise only shell construction and generated configs, never a real container."""

import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

import yaml

LAUNCH = Path(__file__).resolve().parents[1] / "launch"
MAPPING_ARGS = [
    "--lidar-height",
    "0.497",
    "--height-source",
    "fixture",
    "--min-height",
    "0.10",
    "--max-height",
    "1.20",
]
SCRIPTS = ("mapping", "mapping_view", "localization", "waypoints")
BASH = "/bin/bash"


def put(path, contents=b"fixture\n", executable=False):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(contents if isinstance(contents, bytes) else contents.encode())
    if executable:
        path.chmod(0o755)
    return path


def sha(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


@unittest.skipUnless(sys.platform == "linux", "使用 Linux / WSL 的 bash 运行启动测试")
class LaunchTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="lite3 fake ")
        self.addCleanup(tmp.cleanup)
        self.base = base = Path(tmp.name)
        self.bin = base / "bin"
        self.bin.mkdir()
        # Deliberately exclude the system PATH. No real docker, ssh, xauth,
        # ip, or ss binary can be reached, even if a test stub is missing.
        for name in ["awk", "sed", "realpath", "mkdir", "mktemp", "id", "date"]:
            (self.bin / name).symlink_to(shutil.which(name))
        (self.bin / "python3").symlink_to(sys.executable)
        for name, body in {
            "ip": "echo '1: enP8p1s0 inet 192.168.2.88/24'",
            "ss": 'echo "$FAKE_BUSY"',
            "xauth": "echo 0000test",
            "sha256sum": """
case "$1" in
  -c) exec /usr/bin/sha256sum "$@";;
  */liblightning.libs.so) echo 87ca489cf33877e516dd62a9ad416d691ad724889e725851b68ae7a3f2611b08;;
  */run_slam_online) echo e40fd4a94d4350f707c0eb13a8e77a115dfd7c866106cfcf5b9d9ac098dbc0c7;;
  *) exit 2;;
esac
""",
        }.items():
            put(self.bin / name, "#!/bin/bash\n" + body + "\n", True)
        self.trace = base / "args.jsonl"
        put(
            self.bin / "docker",
            """#!/usr/bin/python3
import json, os, sys
args = sys.argv[1:]
with open(os.environ["TRACE"], "a") as f:
    print(json.dumps(args), file=f)
if args[:2] == ["image", "inspect"]:
    sys.exit(int(os.environ.get("MISSING_IMAGE", "0")))
if args[0] == "inspect":
    print("true|" + os.environ["L3_SLAM_IMAGE"] + "|fine_g2p5trial")
elif args[0] == "run":
    if "-i" in args:
        sys.stdin.read()
    if "-d" in args:
        print("a" * 64)
elif args[0] != "ps":
    sys.exit(14)
""",
            True,
        )
        self.light, self.nav = base / "slam", base / "nav"
        self.trial, self.viewer = base / "trial", base / "viewer"
        self.logs, self.runs = base / "logs", base / "runs"
        self.points = base / "points"
        self.env = {
            "HOME": str(base),
            "PATH": str(self.bin),
            "TRACE": str(self.trace),
            "DISPLAY": ":mock",
            "LANG": "C.UTF-8",
            "PYTHONDONTWRITEBYTECODE": "1",
            "L3_LIGHT": str(self.light),
            "L3_NAV": str(self.nav),
            "L3_TRIAL": str(self.trial),
            "L3_LOGS": str(self.logs),
            "L3_RUNS": str(self.runs),
            "L3_RADAR": str(base / "radar"),
            "L3_VIEWER": str(self.viewer),
            "L3_WAYPOINTS": str(self.points),
            "L3_RUNTIME": str(base / "runtime"),
            "L3_TEMPLATE": str(base / "template"),
            "L3_GUI_IMAGE": "fixture/gui:v2",
            "L3_SLAM_IMAGE": "fixture/slam:v2",
        }
        self.driver = self.light / "driver_ws"
        (self.driver / "src/ROS_SDK/vanjee_lidar_sdk/Log").mkdir(parents=True)
        put(self.driver / "install/setup.bash")
        put(
            self.driver / "install/vanjee_lidar_sdk/lib/vanjee_lidar_sdk/vanjee_lidar_sdk_node",
            executable=True,
        )
        for asset in [
            "wlr_adapter_fast.py",
            "map_relay.py",
            "live_inside.sh",
            "make_live_config.py",
            "fine_resolution/no_loop/make_fine_no_loop_config.py",
            "lightning-live.rviz",
        ]:
            put(self.light / "live" / asset)
        for asset in [
            "rviz/waypoints.rviz",
            "robot_body_markers.py",
            "record_waypoints.py",
            "waypoint_markers.py",
        ]:
            put(self.nav / asset)
        put(base / "runtime/wlr_adapter.py")
        put(base / "radar/config.yaml")
        put(base / "template/wlr722-offline.yaml")
        put(self.viewer / "publisher.py")
        self.clone = self.trial / "integration_clone"
        put(self.clone / "install/lightning/lib/lightning/run_slam_online", executable=True)
        put(self.clone / "install/lightning/lib/liblightning.libs.so")
        lines = []
        for filename in ("g2p5_map.h", "g2p5_map.cc", "g2p5_subgrid.h", "g2p5.cc"):
            f = put(self.clone / "src/src/core/g2p5" / filename)
            lines.append(f"{sha(f)}  /previous/host/{f.relative_to(self.trial)}\n")
        put(self.trial / "integration-clone-candidate-sha256.txt", "".join(lines))
        install = self.light / "install_map_match"
        put(install / "setup.bash")
        binary = put(install / "lightning/lib/lightning/run_loc_online", executable=True)
        self.overlay = self.light / "live/ndt_runtime_20261206_8d412a3a"
        lib = put(self.overlay / "liblightning.libs.so")
        put(self.overlay / "runtime.sha256", f"{sha(binary)}  {binary.relative_to(install)}\n")
        put(self.overlay / "candidate.sha256", f"{sha(lib)}  {lib.name}\n")
        self.tag = "live_g2p5trial_20261201-201328-480516611"
        self.payload = base / "maps/lab/payload" / self.tag
        self.grid = self.payload / "data" / self.tag
        for name in ("global.pcd", "map.pgm", "map.yaml", "index.txt"):
            put(self.grid / name)
        put(self.payload / "data/path_1.txt")
        put(self.payload / "lightning-live.yaml", b"system: {}\nlidar_loc: {}\nmaps: {}\n")

    def launch(self, script, *args, fail=False, **env):
        self.trace.write_bytes(b"")
        p = subprocess.run(
            [BASH, LAUNCH / (script + ".sh"), *args],
            env={**self.env, **env},
            cwd=self.base,
            text=True,
            capture_output=True,
            timeout=12,
        )
        self.assertEqual(p.returncode != 0, fail, f"{p.returncode}, {p.stdout} {p.stderr}")
        calls = [json.loads(line) for line in self.trace.read_text().splitlines()]
        runs = [call for call in calls if call[0] == "run"]
        if fail:
            self.assertEqual([], runs)
        else:
            image = self.env[
                "L3_SLAM_IMAGE" if script in ("mapping", "localization") else "L3_GUI_IMAGE"
            ]
            self.assertIn(["image", "inspect", image], calls)
            self.assertTrue(runs)
            for cmd in runs:
                self.assertIn("--pull=never", cmd[: cmd.index(image)])
                self.assertNotIn("--privileged", cmd)
                if "-ec" in cmd:
                    # Parse the container-side script, without evaluating it.
                    subprocess.run(
                        [BASH, "-n"],
                        input=cmd[cmd.index("-ec") + 1],
                        text=True,
                        env={"PATH": str(self.bin)},
                        check=True,
                    )
        return runs

    def test_syntax_and_no_image_fallback(self):
        for script in SCRIPTS:
            path = LAUNCH / (script + ".sh")
            subprocess.run([BASH, "-n", path], check=True, env={"PATH": str(self.bin)})
            self.assertNotIn("$HOME/", path.read_text())
        for script, args in (
            ("mapping", MAPPING_ARGS),
            ("mapping_view", []),
            ("localization", [self.payload]),
            ("waypoints", [self.payload]),
        ):
            self.launch(script, *args, fail=True, MISSING_IMAGE="1")

    def test_mapping_and_rviz(self):
        config, mapper = self.launch("mapping", *MAPPING_ARGS)
        (run,) = self.runs.iterdir()
        self.assertTrue((run / "driver-log").is_dir())
        self.assertIn("WLR_LIDAR_HEIGHT=0.497", config)
        self.assertIn(f"org.lite3.lightning.run={run}", mapper)
        self.assertIn("org.lite3.lightning.mode=fine_g2p5trial", mapper)
        self.assertIn(f"type=bind,src={self.clone},dst=/lightning,readonly", mapper)
        self.assertIn(f"type=bind,src={self.driver},dst=/workspace,readonly", mapper)
        self.assertIn(
            f"type=bind,src={run}/driver-log,dst=/workspace/src/ROS_SDK/vanjee_lidar_sdk/Log", mapper
        )
        self.assertIn(f"type=bind,src={run},dst=/run-data", mapper)
        (view,) = self.launch("mapping_view")
        self.assertIn("ROS_DOMAIN_ID=188", view)
        self.assertIn(f"type=bind,src={self.light}/live,dst=/config,readonly", view)

    def test_localization_configuration_and_writable_mounts(self):
        (loc,) = self.launch("localization", "--nav", self.payload)
        (work,) = self.logs.iterdir()
        config = yaml.safe_load((work / "localization.yaml").read_text())
        self.assertEqual(config["system"]["map_path"], "/map")
        self.assertFalse(config["lidar_loc"]["loc_on_kf"])
        self.assertFalse(config["maps"]["save_dyn_when_quit"])
        self.assertIn("LITE3_NDT_REPLAY_EPSILON=0.03", loc)
        self.assertIn(f"type=bind,src={self.grid},dst=/map,readonly", loc)
        self.assertIn(f"type=bind,src={work},dst=/output", loc)
        self.assertIn(
            f"type=bind,src={work}/driver-log,dst=/workspace/src/ROS_SDK/vanjee_lidar_sdk/Log", loc
        )
        self.assertFalse(list(self.payload.glob("localization-*")))

    def test_waypoints_separate_output_and_route_integrity(self):
        (record,) = self.launch("waypoints", "--record", self.payload)
        self.assertIn(f"type=bind,src={self.payload},dst=/saved,readonly", record)
        self.assertIn(f"type=bind,src={self.points}/{self.tag},dst=/recorded_waypoints", record)
        self.assertFalse((self.nav / "waypoints").exists())
        self.assertIn("ROS_DOMAIN_ID=191", record)
        route = put(
            self.base / "route.json",
            json.dumps(
                {
                    "frame_id": "map",
                    "waypoints": [{"id": "wp_1"}],
                    "map_sha256": {k: sha(self.grid / k) for k in ("map.yaml", "map.pgm")},
                }
            ),
        )
        (show,) = self.launch("waypoints", "--show-route", self.payload, route)
        self.assertIn(f"type=bind,src={route},dst=/shown_route.json,readonly", show)
        put(self.grid / "map.yaml", b"changed")
        self.launch("waypoints", "--show-route", self.payload, route, fail=True)
        self.launch("waypoints", fail=True)

    def test_reject_read_only_destinations_busy_driver_and_changed_binaries(self):
        self.launch("mapping", *MAPPING_ARGS, fail=True, L3_RUNS=str(self.light / "runs"))
        self.launch("waypoints", "--record", self.payload, fail=True, L3_WAYPOINTS=str(self.payload))
        self.launch("localization", self.payload, fail=True, L3_LOGS=str(self.payload / "logs"))
        self.launch("mapping", *MAPPING_ARGS, fail=True, FAKE_BUSY="in use")
        self.launch("localization", self.payload, fail=True, FAKE_BUSY="in use")
        put(self.clone / "src/src/core/g2p5/g2p5.cc", b"changed")
        self.launch("mapping", *MAPPING_ARGS, fail=True)
        put(self.overlay / "liblightning.libs.so", b"changed")
        self.launch("localization", self.payload, fail=True)
        self.assertFalse(self.runs.exists())
        self.assertFalse(self.logs.exists())


if __name__ == "__main__":
    unittest.main()
