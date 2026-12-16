#!/usr/bin/env bash
set -Eeuo pipefail
root="${L3_LIGHT:?未设置 Lightning 项目目录}"
diag="${L3_TRIAL:?未设置 G2P5 目录}"
clone="$diag/integration_clone"
radar_config="${L3_RADAR:?未设置雷达配置目录}"
runtime="${L3_RUNTIME:?未设置雷达运行项目目录}"
assets="$root/live"
driver_copy="$root/driver_ws"
image="${L3_SLAM_IMAGE:?未指定建图镜像}"
runs="${L3_RUNS:?未指定独立建图目录}"
template="${L3_TEMPLATE:-$root/offline/run-20261130_2}"
container=wlr722-lightning-live
domain=188

check_mount_paths() {
  local path
  for path in "$@"; do
    [[ "$path" == /* && "$path" != *[,\"]* && "$path" != *$'\n'* && "$path" != *$'\r'* ]] ||
      { printf '挂载路径必须为绝对路径且不能含逗号、双引号或换行 %q\n' "$path" >&2; exit 2; }
  done
}
check_mount_paths "$root" "$diag" "$radar_config" "$runtime" "$runs" "$template"

if [[ "${1:-}" == --stop ]]; then
  [[ $# == 1 ]] || exit 2
  cid="$(docker inspect --type container -f '{{.Id}}' "$container")"
  [[ "$cid" =~ ^[a-f0-9]{64}$ ]] || exit 1
  props="$(docker inspect --type container -f '{{.Config.Image}}|{{index .Config.Labels "org.lite3.lightning.mode"}}|{{index .Config.Labels "org.lite3.lightning.run"}}' "$cid")"
  [[ "$props" == "$image|fine_g2p5trial|$runs/"live_g2p5trial_* ]] ||
    { echo '容器不属于当前建图项目。' >&2; exit 1; }
  exec docker stop --time 45 "$cid"
fi
if [[ $# -ne 8 || "$1" != --lidar-height || "$3" != --height-source || "$5" != --min-height || "$7" != --max-height || -z "$4" ]]; then
  echo '用法：bash mapping.sh --lidar-height 米 --height-source 来源 --min-height 米 --max-height 米' >&2
  echo '示例：--lidar-height 0.50 --height-source 示例 --min-height 0.10 --max-height 1.20（请按现场测量和验证设置）' >&2
  exit 2
fi
lidar_height="$2"
height_source="$4"
min_height="$6"
max_height="$8"
python3 - "$lidar_height" "$min_height" "$max_height" <<'VALIDATE'
import math, sys
try:
    height, lo, hi = (float(x) for x in sys.argv[1:])
    if not all(math.isfinite(x) for x in (height, lo, hi)) or height <= 0 or lo < 0 or hi <= lo:
        raise ValueError()
except ValueError:
    raise SystemExit('高度须为有限数值，雷达距地 > 0，障碍高度满足 0 <= 最低 < 最高')
VALIDATE
docker image inspect "$image" >/dev/null
test -x "$clone/install/lightning/lib/lightning/run_slam_online"
test -r "$clone/install/lightning/lib/liblightning.libs.so"
# The source checksum list can refer to the original Jetson's absolute paths.
# Bind each recorded suffix to this configured clone before verifying it.
python3 - "$diag/integration-clone-candidate-sha256.txt" "$clone" <<'VERIFY'
import hashlib
from pathlib import Path
import re
import sys

manifest, clone = map(Path, sys.argv[1:])
clone = clone.resolve(strict=True)
expected = {"g2p5_map.h", "g2p5_map.cc", "g2p5_subgrid.h", "g2p5.cc"}
for line in manifest.read_text(encoding="utf-8").splitlines():
    match = re.fullmatch(r"([a-f0-9]{64})  (?:.*/)?integration_clone/src/src/core/g2p5/([^/]+)", line)
    if not match or match[2] not in expected:
        raise SystemExit("G2P5 候选源码清单格式或路径异常。")
    path = (clone / "src/src/core/g2p5" / match[2]).resolve(strict=True)
    if not path.is_relative_to(clone) or hashlib.sha256(path.read_bytes()).hexdigest() != match[1]:
        raise SystemExit(f"G2P5 源码校验失败 {match[2]}")
    expected.remove(match[2])
if expected:
    raise SystemExit("G2P5 源码清单不完整。")
VERIFY
expected_lib=87ca489cf33877e516dd62a9ad416d691ad724889e725851b68ae7a3f2611b08
expected_exe=e40fd4a94d4350f707c0eb13a8e77a115dfd7c866106cfcf5b9d9ac098dbc0c7
[[ "$(sha256sum "$clone/install/lightning/lib/liblightning.libs.so" | awk '{print $1}')" == "$expected_lib" ]] || { echo '候选动态库哈希不符，取消启动。' >&2; exit 1; }
[[ "$(sha256sum "$clone/install/lightning/lib/lightning/run_slam_online" | awk '{print $1}')" == "$expected_exe" ]] || { echo '候选程序哈希不符，取消启动。' >&2; exit 1; }
echo '使用 G2P5 合并候选；仅供现场建图试验，地图须验证。'

test -r "$radar_config/config.yaml"
test -r "$runtime/wlr_adapter.py"
test -r "$assets/wlr_adapter_fast.py"
test -r "$assets/map_relay.py"
test -r "$assets/live_inside.sh"
test -r "$assets/make_live_config.py"
test -r "$assets/fine_resolution/no_loop/make_fine_no_loop_config.py"
test -r "$template/wlr722-offline.yaml"
existing="$(docker ps -aq --filter "name=^/$container$")"
[[ -z "$existing" ]] || { echo '建图容器已存在，请先检查状态。' >&2; exit 1; }

if ! ip -4 -o address show dev enP8p1s0 | awk '$4 == "192.168.2.88/24" { found=1 } END { exit !found }'; then
  echo '雷达网口缺少 192.168.2.88/24。' >&2
  exit 1
fi
listener="$(ss -H -lun 'sport = :3001')"
if [[ -n "$listener" ]]; then
  echo 'UDP 3001 已有监听，请先结束使用该端口的建图或雷达程序。' >&2
  exit 1
fi
test -r "$driver_copy/install/setup.bash"
test -x "$driver_copy/install/vanjee_lidar_sdk/lib/vanjee_lidar_sdk/vanjee_lidar_sdk_node"
# The vendor driver opens this path under the read-only workspace. Only its
# nested log mount is writable, and must already have a mount point.
test -d "$driver_copy/src/ROS_SDK/vanjee_lidar_sdk/Log"
destination="$(realpath -m -- "$runs")/"
[[ "$destination" != */maps/*/payload/* ]] || { echo '禁止写入已保存的地图包。' >&2; exit 1; }
for project in "$root" "$diag" "$radar_config" "$runtime" "$template"; do
  [[ "$destination" != "$(realpath -e "$project")/"* ]] ||
    { echo '建图目录不能写入项目源码或配置目录。' >&2; exit 1; }
done
stamp="$(date +%Y%m%d-%H%M%S-%N)"
map_name="live_g2p5trial_$stamp"
run_dir="$runs/$map_name"
mkdir -p "$runs"
mkdir "$run_dir"
mkdir "$run_dir/driver-log"
docker run --pull=never --rm --network none --user "$(id -u):$(id -g)" \
  -e HOME=/tmp -e WLR_MAP_NAME="$map_name" \
  -e WLR_LIDAR_HEIGHT="$lidar_height" -e WLR_HEIGHT_SOURCE="$height_source" \
  -e WLR_OBSTACLE_MIN="$min_height" -e WLR_OBSTACLE_MAX="$max_height" \
  --mount "type=bind,src=$assets,dst=/assets,readonly" \
  --mount "type=bind,src=$template,dst=/test-template,readonly" \
  --mount "type=bind,src=$run_dir,dst=/run-data" \
  -w /run-data "$image" python3 /assets/fine_resolution/no_loop/make_fine_no_loop_config.py
docker run --pull=never -d --rm --init --name "$container" --network host --ipc host \
  --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_DOMAIN_ID="$domain" \
  -e ROS_LOCALHOST_ONLY=1 -e OMP_NUM_THREADS=2 -e PYTHONUNBUFFERED=1 -e WLR_MAP_NAME="$map_name" \
  -e WLR_ADAPTER_SCRIPT=/lightning/live/wlr_adapter_fast.py \
  --label "org.lite3.lightning.mode=fine_g2p5trial" \
  --label "org.lite3.lightning.run=$run_dir" \
  --mount "type=bind,src=$driver_copy,dst=/workspace,readonly" \
  --mount "type=bind,src=$run_dir/driver-log,dst=/workspace/src/ROS_SDK/vanjee_lidar_sdk/Log" \
  --mount "type=bind,src=$radar_config,dst=/radar,readonly" \
  --mount "type=bind,src=$runtime,dst=/runtime,readonly" \
  --mount "type=bind,src=$clone,dst=/lightning,readonly" \
  --mount "type=bind,src=$assets,dst=/lightning/live,readonly" \
  --mount "type=bind,src=$run_dir,dst=/run-data" \
  -w /run-data "$image" bash /lightning/live/live_inside.sh
printf '本次日志和地图目录 %s\n' "$run_dir"
printf '查看日志 docker exec %s tail -f /run-data/lightning.log\n' "$container"
printf '停止建图并登记地图 lite3 stop_mapping\n'
