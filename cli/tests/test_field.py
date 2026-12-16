"""Offline shell contract tests. Isolated PATH has no real Docker, ROS or network programs."""

import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


@unittest.skipUnless(sys.platform == "linux", "Linux shell adapter")
class FieldShell(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.host = host = Path(temp.name)
        self.bin = host / "bin"
        self.bin.mkdir()
        for name in "id realpath basename flock awk grep mkdir mktemp date tee cp cat".split():
            (self.bin / name).symlink_to(shutil.which(name))
        ver = host / "profile/runtime"
        ver.mkdir(parents=True)
        (ver / "velocity_bridge.py").write_bytes(b"operator_authorized_mode_switch")
        session = host / "session"
        session.mkdir()
        for name in ("mission.json", "executing", "route.json"):
            (session / name).write_bytes(b"{}")
        run = host / "runs/test"
        maps = run / "data/test"
        maps.mkdir(parents=True)
        (maps / "map.yaml").write_bytes(b"image: map.pgm")
        self.env = dict(
            PATH=str(self.bin),
            HOME=str(host),
            L3_SESSION=str(session),
            L3_RUNTIME=str(ver),
            L3_NAV_IMAGE="lite3-nav2:from-zero-20261201",
            LITE3_NAV_RUN=str(run),
        )
        self.script = host / "field.sh"
        self.script.write_text(
            (ROOT / "field.sh").read_text().replace("/tmp/lite3-nav-loop.lock", str(host / "loop.lock"))
        )
        self.stub("ip", 'echo "1: enP8p1s0 inet 192.168.1.103/24"')
        self.stub(
            "docker",
            r"""
echo "$*" >> "$HOME/mock.log"
case "$1" in
inspect) echo "$LITE3_NAV_RUN/data/test" ;;
cp) exit 0 ;;
run)
    if [[ "$2" == -i && "$*" == *"route-runner check"* ]]; then exit 0; fi
    [[ "$2" == --cidfile && "$*" == *"org.lite3.session=session"* ]] || exit 9
    echo "id-$3" > "$3"
    if [[ "$*" == *"--name lite3-nav-diagnostics"* && "$CANCEL" == 1 ]]; then
        echo stopped > "$L3_SESSION/cancel"
    fi
    ;;
stop) [[ "$4" == id-* ]] || exit 4 ;;
*) exit 1 ;;
esac""",
        )

    def stub(self, name, code):
        stub = self.bin / name
        stub.write_text("#!/bin/bash\nset -e\n" + code + "\n")
        stub.chmod(0o700)

    def invoke(self, cancel=False):
        p = subprocess.run(
            [
                "/bin/bash",
                self.script,
                "--execute-vendor-mode",
                self.host / "session/route.json",
                "--approach-start",
            ],
            cwd=self.host,
            env=dict(self.env, CANCEL=str(int(cancel))),
            capture_output=True,
            text=True,
            timeout=5,
        )
        self.assertEqual(p.returncode, 130 if cancel else 0, p.stdout + p.stderr)
        return (self.host / "mock.log").read_text()

    def test_field_labels_and_cleanup(self):
        log = self.invoke()
        self.assertEqual(log.count("org.lite3.session=session"), 3)
        self.assertIn("route-runner execute --approach-start --snapshot-on-stop", log)
        self.assertIn("stop --timeout 4 id-", log)
        self.assertIn("stop --timeout 8 id-", log)

    def test_check_uses_clean_image_and_never_starts_bridge(self):
        env = self.env.copy()
        del env["L3_SESSION"]
        subprocess.run(
            ["/bin/bash", self.script, "--check", self.host / "session/route.json", "--approach-start"],
            cwd=self.host,
            env=env,
            check=True,
            timeout=6,
        )
        log = (self.host / "mock.log").read_text()
        self.assertIn("lite3-nav2:from-zero-20261201", log)
        self.assertIn("route-runner check --approach-start", log)
        self.assertNotIn("lite3-nav-velocity", log)
        self.assertNotIn("lite3-nav-diagnostics", log)
        self.assertNotIn("--execute-vendor-mode", log)

    def test_stop_during_startup(self):
        log = self.invoke(cancel=True)
        self.assertNotIn("--name lite3-nav-velocity", log)
        self.assertNotIn("route-runner execute", log)
        self.assertIn("stop --timeout 8 id-", log)
