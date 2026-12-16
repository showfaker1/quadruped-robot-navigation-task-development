#!/usr/bin/env bash
set -euo pipefail
[[ "$#" == 1 && "$1" == --front-180 ]] || exit 2
exe="$L3_OBSTACLE/build/obstacle_cloud_cpp"
[[ -x "$exe" ]] || { echo "缺少前向点云可执行文件 $exe" >&2; exit 1; }
exec docker run --rm -d --init --name lite3-nav-obstacles \
  --pull=never --network host --ipc host --read-only --tmpfs /tmp \
  --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_LOG_DIR=/tmp/ros -e ROS_DOMAIN_ID=191 -e ROS_LOCALHOST_ONLY=1 \
  --mount "type=bind,src=$exe,dst=/work/obstacle_cloud_cpp,readonly" \
  --entrypoint /bin/bash "$L3_NAV_IMAGE" \
  -ec 'source /opt/ros/humble/setup.bash; exec /work/obstacle_cloud_cpp --ros-args -p max_range_m:=5.3 -p "front_only:=$1"' obstacle-cloud true
