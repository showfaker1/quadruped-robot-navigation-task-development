#!/usr/bin/env bash
# Only inspect the existing host images. Never build, pull, retag or launch any project.
set -euo pipefail
roles=(base slam nav gui)
tags=(
    lite3-ros2-base:oldboard-repro-20261116
    lite3-lightning-wlr722:humble
    lite3-nav2:from-zero-20261201
    lite3-wlr722-rviz-capture:humble
)
die() { printf '%s\n' "$*" >&2; exit 1; }
(( $# <= 1 )) || die '用法 lite3 image plan 或 lite3 image verify'
case "${1---plan}" in
    --plan)
        printf '现有镜像接入计划，未调用 Docker\n基础环境  %s\n' "${tags[0]}"
        printf '  ├─ 建图、定位、状态观测  %s\n' "${tags[1]}"
        printf '  ├─ 导航、避障、录包      %s\n' "${tags[2]}"
        printf '  └─ RViz 显示与打点       %s\n' "${tags[3]}"
        printf 'lite3 image verify 核对架构和基础层，再在断网、无项目挂载的临时容器内检查依赖。\n'
        exit 0 ;;
    --verify) ;;
    *) die '用法 lite3 image plan 或 lite3 image verify' ;;
esac
(( EUID != 0 )) || die '请用有 Docker 权限的普通项目用户核验镜像。'
command -v docker >/dev/null || die '未找到 Docker。'
ids=()
# Inspect all four before starting any test. Use the immutable IDs for execution.
for i in "${!roles[@]}"; do
    tag=${tags[i]}
    info=$(docker image inspect --format '{{.Id}} {{.Os}}/{{.Architecture}} {{join .RootFS.Layers " "}}' "$tag") ||
        die "请确认本机已有镜像 $tag 且当前用户能访问 Docker。"
    read -r id arch layers <<< "$info"
    [[ $id =~ ^sha256:[0-9a-f]{64}$ && $arch == linux/arm64 && -n $layers ]] ||
        die "镜像缺少有效 ID、ARM64 架构或层信息 $tag"
    if (( i == 0 )); then
        base_layers=$layers
    else
        [[ $layers == "$base_layers "* ]] || die "镜像与当前基础环境的层不一致 $tag"
    fi
    ids+=("$id")
    printf '已核对 %s  %s  %s\n' "$tag" "$arch" "$id"
done

for i in "${!roles[@]}"; do
    printf '依赖检查 %s\n' "${tags[i]}"
    docker run --rm -i --user "$(id -u):$(id -g)" --network none --pull=never \
        --read-only --tmpfs /tmp --workdir /tmp --cap-drop ALL --security-opt no-new-privileges \
        -e HOME=/tmp -e ROS_LOG_DIR=/tmp/ros -e PYTHONDONTWRITEBYTECODE=1 \
        -e NVIDIA_VISIBLE_DEVICES=void --entrypoint /bin/bash "${ids[i]}" -es -- "${roles[i]}" <<'CHECK'
set -eo pipefail
source /opt/ros/humble/setup.bash
[[ $ROS_DISTRO == humble && $(id -u) != 0 ]]
command -v ros2 >/dev/null
python3 -B -c 'import rclpy; from std_msgs.msg import String'
case "$1" in
    base)
        for tool in colcon cmake g++; do command -v "$tool" >/dev/null; done ;;
    slam)
        ros2 pkg prefix pcl_conversions >/dev/null
        ros2 pkg prefix pcl_ros >/dev/null
        python3 -B - <<'PY'
import numpy, yaml
from sensor_msgs.msg import PointCloud2, Imu
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import MarkerArray
PY
        ;;
    nav)
        for pkg in nav2_navfn_planner nav2_regulated_pure_pursuit_controller nav2_controller \
            nav2_planner nav2_map_server nav2_velocity_smoother nav2_bt_navigator \
            nav2_costmap_2d nav2_lifecycle_manager rosbag2_storage_default_plugins; do
            ros2 pkg prefix "$pkg" >/dev/null
        done
        ros2 bag record --help >/dev/null
        python3 -B - <<'PY'
import launch_ros
from nav2_msgs.action import NavigateToPose, ComputePathToPose, FollowPath
from lifecycle_msgs.srv import GetState
from rosbag2_interfaces.srv import Snapshot
from tf2_ros import Buffer, TransformException, TransformListener
from std_srvs.srv import SetBool, Trigger
PY
        ;;
    gui)
        for tool in xauth xdpyinfo; do command -v "$tool" >/dev/null; done
        ros2 pkg prefix rviz2 >/dev/null
        ros2 pkg prefix rviz_default_plugins >/dev/null
        python3 -B - <<'PY'
import numpy, yaml
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import MarkerArray
PY
        ;;
esac
printf '通过 %s\n' "$1"
CHECK
done
printf '四个现有镜像的基础层和分项依赖核验通过。未启动任何项目，未测试设备或实机运行。\n'
