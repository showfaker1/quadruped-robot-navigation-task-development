#!/usr/bin/env bash
set -Eeuo pipefail

nav_localization=false
if [[ "${1:-}" == --nav ]]; then
  nav_localization=true
  shift
fi

if [[ $# -ne 1 ]]; then
  echo '用法：bash localization.sh [--nav] 本轮建图目录' >&2
  exit 2
fi
root="${L3_LIGHT:?未指定 Lightning 项目目录}"
assets="$root/live"
radar_config="${L3_RADAR:?未指定雷达配置目录}"
logs="${L3_LOGS:?未指定独立日志目录}"
image="${L3_SLAM_IMAGE:?未指定定位镜像}"

check_mount_paths() {
  local path
  for path in "$@"; do
    [[ "$path" == /* && "$path" != *[,\"]* && "$path" != *$'\n'* && "$path" != *$'\r'* ]] ||
      { printf '挂载路径必须为绝对路径且不能含逗号、双引号或换行 %q\n' "$path" >&2; exit 2; }
  done
}
check_mount_paths "$root" "$radar_config" "$logs"
docker image inspect "$image" >/dev/null
test -r "$radar_config/config.yaml"
test -r "$assets/wlr_adapter_fast.py"
test -r "$root/driver_ws/install/setup.bash"
test -x "$root/driver_ws/install/vanjee_lidar_sdk/lib/vanjee_lidar_sdk/vanjee_lidar_sdk_node"
test -d "$root/driver_ws/src/ROS_SDK/vanjee_lidar_sdk/Log"
if [[ -z "${LIGHTNING_INSTALL_DIR:-}" ]]; then
    if [[ -e "$root/install_map_match" || -L "$root/install_map_match" ]]; then
        LIGHTNING_INSTALL_DIR="$root/install_map_match"
    else
        LIGHTNING_INSTALL_DIR="$root/install"
    fi
fi
runtime="$(realpath -e -- "$LIGHTNING_INSTALL_DIR")"
check_mount_paths "$runtime"
[[ -x "$runtime/lightning/lib/lightning/run_loc_online" && -r "$runtime/setup.bash" ]] || {
    echo '指定的 Lightning install 目录不完整。' >&2
    exit 1
}
ndt_epsilon="${LITE3_NDT_EPSILON:-0.03}"
case "$ndt_epsilon" in
    0.1) ;;
    0.03|0.05)
        ndt_overlay="$assets/ndt_runtime_20261206_8d412a3a"
        if ! (cd "$runtime" && sha256sum -c --status "$ndt_overlay/runtime.sha256"); then
            echo 'NDT 候选库与当前 Lightning 安装不匹配。请使用已校验的安装，或用 LITE3_NDT_EPSILON=0.1 启动原版。' >&2
            exit 1
        fi
        (cd "$ndt_overlay" && sha256sum -c --status candidate.sha256) || {
            echo 'NDT 候选库校验失败。请使用 LITE3_NDT_EPSILON=0.1 回退原版。' >&2
            exit 1
        }
        ;;
    *)
        echo 'LITE3_NDT_EPSILON 支持 0.03、0.05 和原版 0.1。' >&2
        exit 2
        ;;
esac
run="$(realpath -e -- "$1")"
map="$run/data/${run##*/}"
check_mount_paths "$run"
[[ ! -L "$run/data" && ! -L "$map" ]] || { echo "拒绝地图目录链接。" >&2; exit 1; }
test -s "$run/lightning-live.yaml"
for file in map.yaml map.pgm global.pcd index.txt; do
  [[ -s "$map/$file" ]] || { printf '缺少地图文件 %s\n' "$map/$file" >&2; exit 1; }
done

if ! ip -4 -o address show dev enP8p1s0 | awk '$4 == "192.168.2.88/24" { found=1 } END { exit !found }'; then
  echo '雷达网口缺少 192.168.2.88/24。' >&2
  exit 1
fi
listener="$(ss -H -lun 'sport = :3001')"
if [[ -n "$listener" ]]; then
  echo 'UDP 3001 已有监听，请先结束使用该端口的建图或雷达程序。' >&2
  exit 1
fi
destination="$(realpath -m -- "$logs")/"
[[ "$destination" != */maps/*/payload/* ]] || { echo '禁止写入已保存的地图包。' >&2; exit 1; }
for project in "$root" "$runtime" "$radar_config" "$run"; do
  [[ "$destination" != "$(realpath -e "$project")/"* ]] ||
    { echo '日志不能写入项目源码、配置或地图目录。' >&2; exit 1; }
done
mkdir -p -- "$logs"
work="$(mktemp -d "$logs/localization-check.XXXXXX")"
mkdir "$work/driver-log"
python3 - "$run/lightning-live.yaml" "$work/localization.yaml" "$nav_localization" <<'PY'
from pathlib import Path
import sys

import yaml

source, target = map(Path, sys.argv[1:3])
config = yaml.safe_load(source.read_text())
config['system'].update(map_path='/map', with_ui=False, with_2dui=False, with_g2p5=False,
                        use_init_pose=False, use_imu_orient=False, pub_tf=True, pub_odom=True,
                        enable_lidar_loc_rviz=True, rviz_current_scan_topic='/lightning/current_scan',
                        enable_path_rviz=False)
config['lidar_loc']['update_dynamic_cloud'] = False
if sys.argv[3] == 'true':
    config['lidar_loc']['loc_on_kf'] = False
    config['system'].update(enable_lidar_loc_skip=True, lidar_loc_skip_num=2)
config['maps'].update(load_dyn_cloud=False, save_dyn_when_quit=False, save_dyn_when_unload=False)
target.write_text(yaml.safe_dump(config, sort_keys=False))
PY
printf '定位日志 %s/localization.log\n' "$work"
printf '请保持站稳，在 RViz 用 2D Pose Estimate 指定实际位置和朝向。\n'
exec docker run --pull=never --rm --init --name wlr722-localization-check --network host --ipc host \
  --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_DOMAIN_ID=191 -e ROS_LOCALHOST_ONLY=1 \
  -e OMP_NUM_THREADS=2 -e PYTHONUNBUFFERED=1 \
  -e "LITE3_NDT_REPLAY_EPSILON=$ndt_epsilon" \
  --mount "type=bind,src=$root,dst=/lightning,readonly" \
  --mount "type=bind,src=$runtime,dst=/lightning/install,readonly" \
  --mount "type=bind,src=$root/driver_ws,dst=/workspace,readonly" \
  --mount "type=bind,src=$work/driver-log,dst=/workspace/src/ROS_SDK/vanjee_lidar_sdk/Log" \
  --mount "type=bind,src=$radar_config,dst=/radar,readonly" \
  --mount "type=bind,src=$map,dst=/map,readonly" \
  --mount "type=bind,src=$work,dst=/output" -w /output \
  "$image" bash -ec '
    source /opt/ros/humble/setup.bash
    source /workspace/install/setup.bash
    source /lightning/install/setup.bash
    locator_env=()
    if [[ "$LITE3_NDT_REPLAY_EPSILON" != 0.1 ]]; then
      locator_env+=("LD_LIBRARY_PATH=/lightning/live/ndt_runtime_20261206_8d412a3a${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}")
    fi
    pids=()
    cleanup() {
      if (( ${#pids[@]} )); then
        kill -TERM "${pids[@]}" 2>/dev/null || true
        wait || true
      fi
    }
    trap cleanup EXIT
    trap "exit 130" INT
    trap "exit 143" TERM
    env "${locator_env[@]}" /lightning/install/lightning/lib/lightning/run_loc_online --config /output/localization.yaml \
      > >(tee /output/localization.log) 2>&1 &
    pids+=("$!")
    python3 /lightning/live/wlr_adapter_fast.py > /output/adapter.log 2>&1 &
    pids+=("$!")
    /workspace/install/vanjee_lidar_sdk/lib/vanjee_lidar_sdk/vanjee_lidar_sdk_node \
      --ros-args -p config_path:=/radar/config.yaml > /output/radar.log 2>&1 &
    pids+=("$!")
    wait -n "${pids[@]}"
  '
