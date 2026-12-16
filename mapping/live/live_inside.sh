#!/usr/bin/env bash
set -Eeuo pipefail
exec > >(tee -a /run-data/launcher.log) 2>&1
set +u
source /opt/ros/humble/setup.bash
source /workspace/install/setup.bash
source /lightning/install/setup.bash
set -u
mkdir -p /tmp/wlr722-calibration /run-data/data
mapper=''
adapter=''
driver=''
relay=''
cleanup() {
  trap - EXIT INT TERM
  echo '正在停止雷达与适配器，并请求保存 Lightning 地图。'
  for child in "$driver" "$adapter" "$relay"; do
    [[ -n "$child" ]] && kill -TERM "$child" 2>/dev/null || true
  done
  if [[ -n "$mapper" ]] && kill -0 "$mapper" 2>/dev/null; then
    kill -INT "$mapper" 2>/dev/null || true
  fi
  deadline=$((SECONDS + 35))
  while (( SECONDS < deadline )); do
    alive=0
    for child in "$driver" "$adapter" "$mapper" "$relay"; do
      if [[ -n "$child" ]] && kill -0 "$child" 2>/dev/null; then alive=1; fi
    done
    (( alive )) || break
    sleep 0.2
  done
  for child in "$driver" "$adapter" "$mapper" "$relay"; do
    if [[ -n "$child" ]] && kill -0 "$child" 2>/dev/null; then
      echo "进程 $child 未在限时内退出，正在结束。" >&2
      kill -KILL "$child" 2>/dev/null || true
    fi
  done
  for child in "$driver" "$adapter" "$mapper" "$relay"; do
    [[ -n "$child" ]] && wait "$child" 2>/dev/null || true
  done
  if [[ -n "${WLR_MAP_NAME:-}" && -s "/run-data/data/$WLR_MAP_NAME/global.pcd" ]]; then
    echo "发现已保存点云：/run-data/data/$WLR_MAP_NAME/global.pcd"
  else
    echo '未发现已保存点云，请检查 lightning.log。' >&2
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
export WLR_RELAY_READY=/run-data/map-relay.ready
python3 /lightning/live/map_relay.py > /run-data/map-relay.log 2>&1 &
relay=$!
relay_deadline=$((SECONDS + 10))
while [[ ! -s "$WLR_RELAY_READY" ]]; do
  if ! kill -0 "$relay" 2>/dev/null || (( SECONDS >= relay_deadline )); then
    echo '地图缓存节点未就绪，已取消建图启动。' >&2
    exit 1
  fi
  sleep 0.2
done
/lightning/install/lightning/lib/lightning/run_slam_online --config /run-data/lightning-live.yaml > /run-data/lightning.log 2>&1 &
mapper=$!
python3 "${WLR_ADAPTER_SCRIPT:-/lightning/live/wlr_adapter_fast.py}" > /run-data/adapter.log 2>&1 &
adapter=$!
/workspace/install/vanjee_lidar_sdk/lib/vanjee_lidar_sdk/vanjee_lidar_sdk_node \
  --ros-args -p config_path:=/radar/config.yaml > /run-data/radar.log 2>&1 &
driver=$!
echo "启动雷达驱动、点云适配器、Lightning-LM，日志保存在本次运行目录。"
wait -n "$mapper" "$adapter" "$driver" "$relay"
echo '一个进程已经退出，正在停止本次其余进程。' >&2
exit 1
