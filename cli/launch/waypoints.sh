#!/usr/bin/env bash
set -Eeuo pipefail

if [[ $# == 0 || "${1:-}" == "--help" ]]; then
  printf '用法：bash %s [--record] 建图运行目录 或 --show-route 建图运行目录 航点JSON\n' "$0"
  [[ $# == 1 ]] && exit 0
  exit 2
fi
project="${L3_NAV:?未指定 Nav2 项目目录}"
viewer="${L3_VIEWER:?未指定地图显示项目目录}"
image="${L3_GUI_IMAGE:?未指定 RViz 镜像}"

check_mount_paths() {
  local path
  for path in "$@"; do
    [[ "$path" == /* && "$path" != *[,\"]* && "$path" != *$'\n'* && "$path" != *$'\r'* ]] ||
      { printf '挂载路径必须为绝对路径且不能含逗号、双引号或换行 %q\n' "$path" >&2; exit 2; }
  done
}
check_mount_paths "$project" "$viewer"
record=false
show_route=
if [[ "${1:-}" == --record ]]; then
    if [[ "$#" -ne 2 ]]; then
        printf '用法：bash %s --record 建图运行目录\n' "$0" >&2
        exit 2
    fi
    record=true
    shift
elif [[ "${1:-}" == --show-route ]]; then
    if [[ "$#" -ne 3 ]]; then
        printf '用法：bash %s --show-route 建图运行目录 航点JSON\n' "$0" >&2
        exit 2
    fi
    show_route="$(realpath -e -- "$3")"
    set -- "$2"
fi
[[ $# == 1 && "$1" != --* ]] || exit 2
run="$(realpath -e -- "$1")"
check_mount_paths "$run"
docker image inspect "$image" >/dev/null
test -r "$viewer/publisher.py"
test -r "$project/rviz/waypoints.rviz"
test -r "$project/robot_body_markers.py"
[[ ! -L "$run/data" && ! -L "$run/data/${run##*/}" ]] ||
  { echo "拒绝地图目录链接。" >&2; exit 1; }
name="${run##*/}"
for file in global.pcd map.pgm map.yaml; do
  [[ -s "$run/data/$name/$file" ]] || {
    printf '缺少已保存的地图文件 %s\n' "$run/data/$name/$file" >&2
    exit 1
  }
done
shopt -s nullglob
paths=("$run"/data/path_*.txt)
[[ ${#paths[@]} -gt 0 ]] || { echo '找不到已保存的轨迹。' >&2; exit 1; }
track="${paths[-1]##*/}"
[[ -n "${DISPLAY:-}" ]] || { echo '请在启用 X11 转发的 MobaXterm 会话中执行。' >&2; exit 1; }
records="$(xauth nlist "$DISPLAY")"
[[ -n "$records" ]] || { echo '未找到 X11 授权。' >&2; exit 1; }

if [[ -n "$show_route" ]]; then
    check_mount_paths "$show_route"
    python3 - "$run/data/$name" "$show_route" <<'CHECK_ROUTE'
import hashlib
import json
import sys
from pathlib import Path

folder, route = map(Path, sys.argv[1:])
record = json.loads(route.read_text())
digests = {name: hashlib.sha256((folder / name).read_bytes()).hexdigest()
           for name in ("map.yaml", "map.pgm")}
if record.get("frame_id") != "map" or record.get("map_sha256") != digests or not record.get("waypoints"):
    raise SystemExit("航点文件为空或与本轮地图不匹配。")
print(f"显示已保存的 {len(record['waypoints'])} 个航点")
CHECK_ROUTE
fi

record_args=()
if "$record"; then
    output="${L3_WAYPOINTS:?未指定独立航点目录}/$name"
    check_mount_paths "$output"
    test -r "$project/record_waypoints.py"
    test -r "$project/waypoint_markers.py"
    [[ ! -L "$output" ]] || { echo '拒绝写入航点目录链接。' >&2; exit 1; }
    destination="$(realpath -m -- "$output")/"
    [[ "$destination" != */maps/*/payload/* ]] || { echo '禁止写入已保存的地图包。' >&2; exit 1; }
    for source in "$project" "$viewer" "$run"; do
      [[ "$destination" != "$(realpath -e "$source")/"* ]] ||
        { echo '航点不能写入项目源码或地图目录。' >&2; exit 1; }
    done
    mkdir -p -- "$output"
    route_file="route_$(date +%Y%m%d_%H%M%S)_$$.json"
    printf '航点文件 %s/%s\n' "$output" "$route_file"
    record_args=(
        -e WAYPOINT_ROUTE="$route_file"
        --mount "type=bind,src=$project/record_waypoints.py,dst=/record_waypoints.py,readonly"
        --mount "type=bind,src=$project/waypoint_markers.py,dst=/waypoint_markers.py,readonly"
        --mount "type=bind,src=$output,dst=/recorded_waypoints"
    )
elif [[ -n "$show_route" ]]; then
    record_args=(
        --mount "type=bind,src=$project/waypoint_markers.py,dst=/waypoint_markers.py,readonly"
        --mount "type=bind,src=$show_route,dst=/shown_route.json,readonly"
    )
fi

printf '%s\n' "$records" | sed 's/^..../ffff/' |
  docker run --rm -i --init --pull=never --network host --ipc host \
    --user "$(id -u):$(id -g)" \
    -e HOME=/tmp -e DISPLAY="$DISPLAY" -e ROS_DOMAIN_ID=191 -e ROS_LOCALHOST_ONLY=1 \
    "${record_args[@]}" -e SAVED_RUN_NAME="$name" -e SAVED_TRACK_NAME="$track" \
    --mount "type=bind,src=$viewer,dst=/viewer,readonly" \
    --mount "type=bind,src=$project/rviz/waypoints.rviz,dst=/waypoints.rviz,readonly" \
    --mount "type=bind,src=$project/robot_body_markers.py,dst=/robot_body_markers.py,readonly" \
    --mount "type=bind,src=$run,dst=/saved,readonly" \
    "$image" bash -ec '
      export XAUTHORITY="$(mktemp /tmp/waypoints-xauth.XXXXXX)"
      pids=()
      cleanup() {
        if (( ${#pids[@]} )); then
          kill -TERM "${pids[@]}" 2>/dev/null || true
        fi
        rm -f "$XAUTHORITY"
      }
      trap cleanup EXIT
      xauth -f "$XAUTHORITY" nmerge -
      xdpyinfo >/dev/null || { echo "X11 显示连接失败" >&2; exit 1; }
      export QT_X11_NO_MITSHM=1 LIBGL_ALWAYS_SOFTWARE=1
      source /opt/ros/humble/setup.bash
      scope="run_${SAVED_RUN_NAME//[^[:alnum:]_]/_}"
      ros_args=(--ros-args)
      for topic in pointcloud map path; do
        ros_args+=(-r "/saved_review/$topic:=/saved_review/$scope/$topic")
      done
      python3 /viewer/publisher.py "${ros_args[@]}" &
      pids+=("$!")
      python3 /robot_body_markers.py &
      pids+=("$!")
      if [[ -n "${WAYPOINT_ROUTE:-}" ]]; then
        click_topic="/waypoints/$scope/clicked_point"
        marker_topic="/waypoints/$scope/markers"
        ros_args+=(-r "/clicked_point:=$click_topic" -r "/waypoints/markers:=$marker_topic")
        python3 -u /record_waypoints.py --map "/saved/data/$SAVED_RUN_NAME/map.yaml" \
          --output "/recorded_waypoints/$WAYPOINT_ROUTE" --click-topic "$click_topic" \
          --marker-topic "$marker_topic" &
        pids+=("$!")
      elif [[ -f /shown_route.json ]]; then
        marker_topic="/waypoints/$scope/review_markers"
        ros_args+=(-r "/waypoints/markers:=$marker_topic")
        python3 -u /waypoint_markers.py /shown_route.json --topic "$marker_topic" &
        pids+=("$!")
      fi
      rviz2 -d /waypoints.rviz "${ros_args[@]}"
    '
