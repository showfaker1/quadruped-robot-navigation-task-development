#!/usr/bin/env bash
set -euo pipefail

exec ros2 bag record --snapshot-mode --max-cache-size 67108864 -o "$1" \
    /lite3_nav/local_costmap/costmap_raw /lite3_nav/local_costmap/published_footprint \
    /lite3_nav/lookahead_point /lite3_nav/received_global_plan /lite3_nav/lookahead_collision_arc /lite3_nav/controller_cmd /lite3_nav/limited_cmd /lite3_nav/plan \
    /lite3_nav/obstacle_cloud /nav_readonly/body_status /nav_readonly/leg_odom \
    /lightning/map_localization /nav_readonly/map_anchor /tf /tf_static /rosout
