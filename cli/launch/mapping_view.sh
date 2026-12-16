#!/usr/bin/env bash
set -Eeuo pipefail
root="${L3_LIGHT:?未指定 Lightning 项目目录}"
image="${L3_GUI_IMAGE:?未指定 RViz 镜像}"
[[ $# == 0 ]] || exit 2

check_mount_paths() {
  local path
  for path in "$@"; do
    [[ "$path" == /* && "$path" != *[,\"]* && "$path" != *$'\n'* && "$path" != *$'\r'* ]] ||
      { printf '挂载路径必须为绝对路径且不能含逗号、双引号或换行 %q\n' "$path" >&2; exit 2; }
  done
}
check_mount_paths "$root"
docker image inspect "$image" >/dev/null
test -r "$root/live/lightning-live.rviz"
container=wlr722-lightning-live
state="$(docker inspect --type container -f '{{.State.Running}}|{{.Config.Image}}|{{index .Config.Labels "org.lite3.lightning.mode"}}' "$container")"
[[ "$state" == "true|${L3_SLAM_IMAGE:?未指定建图镜像}|fine_g2p5trial" ]] || {
  echo '未找到当前版本正在运行的 G2P5 建图容器。' >&2; exit 1;
}
[[ -n "${DISPLAY:-}" ]] || { echo '请通过 MobaXterm 启用 X11 转发后重新连接。' >&2; exit 1; }
records="$(xauth nlist "$DISPLAY")"
[[ -n "$records" ]] || { echo '未找到 X11 授权，请检查 MobaXterm X server。' >&2; exit 1; }
printf '%s\n' "$records" | sed 's/^..../ffff/' | \
  docker run --pull=never --rm -i --init --network host --ipc host --user "$(id -u):$(id -g)" \
  -e HOME=/tmp -e DISPLAY="$DISPLAY" -e ROS_DOMAIN_ID=188 -e ROS_LOCALHOST_ONLY=1 \
  --mount "type=bind,src=$root/live,dst=/config,readonly" \
  "$image" bash -ec '
    export XAUTHORITY="$(mktemp /tmp/lightning-xauth.XXXXXX)"
    trap '\''rm -f -- "$XAUTHORITY"'\'' EXIT
    xauth -f "$XAUTHORITY" nmerge -
    xdpyinfo >/dev/null || { echo "X11 显示连接失败" >&2; exit 1; }
    export QT_X11_NO_MITSHM=1 LIBGL_ALWAYS_SOFTWARE=1
    source /opt/ros/humble/setup.bash
    rviz2 -d /config/lightning-live.rviz
  '
