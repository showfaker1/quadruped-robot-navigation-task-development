#!/usr/bin/env bash
set -euo pipefail
[[ "$#" == 1 && "$1" == --matched ]] || exit 2
test -s "$L3_REVIEW/observe.py"
test -s "$L3_REVIEW/leg_history.py"
dest="$(mktemp -d "$L3_LOGS/review.XXXXXXXX")"
echo "采样记录 $dest"
exec docker run --pull=never -d --rm --init --name wlr722-motion-review --network host --ipc host \
    --user "$(id -u):$(id -g)" --env HOME=/tmp --env ROS_DOMAIN_ID=191 --env ROS_LOCALHOST_ONLY=1 \
    --env USE_VALIDATED_MAP_POSE=true --read-only --tmpfs /tmp \
    --mount "type=bind,src=$L3_REVIEW,dst=/review,readonly" \
    --mount "type=bind,src=$dest,dst=/review-data" \
    --entrypoint /bin/bash "$L3_SLAM_IMAGE" -ec '
        source /opt/ros/humble/setup.bash
        exec python3 -B -u /review/observe.py --ros-args -p use_validated_map_pose:=true
    '
