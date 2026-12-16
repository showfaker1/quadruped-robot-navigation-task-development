"""Offline integration check. No host networking, DDS peers, hardware or writable application mounts."""

import os
import subprocess
from pathlib import Path
from catalog import grid, require
from services import check_profile
from workspace import FIXED, DYNAMIC, NAV_IMAGE, SLAM_IMAGE, GUI_IMAGE


def sandbox(image, mounts, script):
    args = [
        "docker",
        "run",
        "--rm",
        "-i",
        "--network",
        "none",
        "--pull=never",
        "--user",
        f"{os.getuid()}:{os.getgid()}",
        "--read-only",
        "--tmpfs",
        "/tmp",
        "--cap-drop",
        "ALL",
        "--security-opt",
        "no-new-privileges",
        "--workdir",
        "/tmp",
        "-e",
        "HOME=/tmp",
        "-e",
        "ROS_LOG_DIR=/tmp/ros",
        "-e",
        "NVIDIA_VISIBLE_DEVICES=void",
        "-e",
        "PYTHONDONTWRITEBYTECODE=1",
        "--entrypoint",
        "/bin/bash",
    ]
    for target, src in mounts.items():
        require(src.exists() and not set(',\n\r"').intersection(str(src)), f"挂载源无效 {src}")
        args += ["--mount", f"type=bind,src={src.resolve(strict=True)},dst={target},readonly"]
    args += [image, "-es"]
    pre = """set -eo pipefail
source /opt/ros/humble/setup.bash
checklibs() {
  test -x "$1"
  ldd "$1" >/tmp/deps.txt
  if grep -F "not found" /tmp/deps.txt; then echo "缺少运行库 $1"; exit 1; fi
}
"""
    subprocess.run(args, input=pre + script, text=True, timeout=75, check=True)


def doctor(cat, dynamic=False):
    w = cat.layout
    run = cat.get()
    version = w.versions / (DYNAMIC if dynamic else FIXED)
    print("离线核验", cat.current(), version.name, check_profile(version), "个运行文件", flush=True)
    locator = w.light / "install_map_match"
    if not locator.exists():
        locator = w.light / "install"
    overlay = w.light / "live/ndt_runtime_20261206_8d412a3a"
    for directory, checks in [(locator, "runtime"), (overlay, "candidate")]:
        subprocess.run(
            ["sha256sum", "--quiet", "-c", overlay / (checks + ".sha256")], cwd=directory, check=True
        )
    for path in [
        w.light / "live/live_inside.sh",
        w.light / "live/wlr_adapter_fast.py",
        w.light / "live/fine_resolution/no_loop/make_fine_no_loop_config.py",
        Path(os.getenv("L3_TEMPLATE", w.light / "offline/run-20261130_2")) / "wlr722-offline.yaml",
        w.review / "observe.py",
        w.review / "leg_history.py",
        w.runtime / "wlr_adapter.py",
        w.radar / "config.yaml",
        w.nav / "rviz/waypoints.rviz",
        w.nav / "robot_body_markers.py",
        w.nav / "record_waypoints.py",
        w.nav / "waypoint_markers.py",
        w.viewer / "publisher.py",
    ]:
        require(path.is_file(), f"缺少宿主项目文件 {path}")
    sandbox(
        SLAM_IMAGE,
        {
            "/lightning/install": locator,
            "/workspace": w.light / "driver_ws",
            "/ndt": overlay,
            "/map": grid(run),
        },
        """
source /workspace/install/setup.bash
source /lightning/install/setup.bash
test -s /map/index.txt
test -s /map/global.pcd
checklibs /workspace/install/vanjee_lidar_sdk/lib/vanjee_lidar_sdk/vanjee_lidar_sdk_node
export LD_LIBRARY_PATH="/ndt:$LD_LIBRARY_PATH"
checklibs /lightning/install/lightning/lib/lightning/run_loc_online
echo '雷达驱动、定位库、三维图挂载通过'
""",
    )
    sandbox(
        SLAM_IMAGE,
        {"/lightning": w.trial / "integration_clone"},
        """
source /lightning/install/setup.bash
checklibs /lightning/install/lightning/lib/lightning/run_slam_online
echo 'G2P5 建图程序动态链接通过'
""",
    )
    sandbox(
        GUI_IMAGE,
        {"/saved": run, "/viewer": w.viewer, "/waypoints.rviz": w.nav / "rviz/waypoints.rviz"},
        """
test -r /viewer/publisher.py
test -s /waypoints.rviz
test -s /saved/lightning-live.yaml
echo '地图显示文件挂载通过'
""",
    )
    mounts = {
        "/work": version / "runtime",
        "/maps": grid(run),
        "/obstacle_cloud_cpp": w.obstacle / "build/obstacle_cloud_cpp",
    }
    if cat.routes():
        route, _ = cat.route()
        print("默认路线", route.stem, flush=True)
        mounts["/route.json"] = route
    sandbox(
        NAV_IMAGE,
        mounts,
        """
checklibs /obstacle_cloud_cpp
test -s /maps/map.pgm
test -s /work/nav2_runtime.yaml
python3 -B - <<'PY'
import sys
from pathlib import Path
sys.path.insert(0,"/work")
from run_loop import read_route
if Path("/route.json").exists():
    start,goals=read_route(Path("/route.json"),Path("/maps"))
    if goals[-1] != ("return_to_start", start): raise RuntimeError("回程目标异常")
    print("导航原程序读取",len(goals)-1,"个航点及返回起点通过")
else:
    print("当前地图尚无路线，仅检查了环境。打点后请再次核验。")
PY
""",
    )
    print("断网检查结束。未启动雷达、定位、导航或速度桥。实际定位和路径须现场另行检查。")
