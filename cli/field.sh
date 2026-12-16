#!/usr/bin/env bash
set -euo pipefail

# Application-private adapter of runtime/run_loop.sh (b23372cc), for the two pinned profiles.
# Only the task manager may supply a live session. Keep all vendor-mode checks below.
work="${L3_RUNTIME:?}"
session="${L3_SESSION:-}"
parent="$PPID"
if [[ "${1:-}" == --execute-vendor-mode ]]; then
    [[ -n "$session" && "$2" == "$session/route.json" ]]
    [[ -f "$session/executing" && -f "$session/mission.json" ]]
fi
can_start() {
    [[ "$PPID" == "$parent" && ! -e "$session/cancel" ]] && kill -0 "$parent" 2>/dev/null
}

if [[ "$#" -lt 2 || "$#" -gt 5 || ( "$1" != --check && "$1" != --execute-vendor-mode ) ]]; then
    printf '用法：bash %s [--check|--execute-vendor-mode] /绝对路径/回环文件.json [--approach-start [--resume-at wp_N]]\n' "$0" >&2
    exit 2
fi
mode=check
resume=(--approach-start)
if [[ "$#" -ge 3 ]]; then
    [[ "$3" == --approach-start ]] || exit 2
    resume=("$3")
    if [[ "$#" -gt 3 ]]; then
        [[ "$#" -ge 5 && "$3" == --approach-start && "$4" == --resume-at && ( "$5" =~ ^wp_[0-9]+$ || "$5" == return_to_start ) ]] || exit 2
        resume+=("$4" "$5")
    fi
fi
route="$(realpath -e -- "$2")"
run="$(realpath -e -- "${LITE3_NAV_RUN:?}")"
maps="$run/data/$(basename -- "$run")"
[[ -f "$route" && -r "$route" && -s "$maps/map.yaml" ]] || exit 1
active_map="$(docker inspect --format '{{range .Mounts}}{{if eq .Destination "/maps"}}{{.Source}}{{end}}{{end}}' wlr722-nav2-runtime)"
[[ "$active_map" == "$maps" ]] || { echo 'Nav2 挂载与本次选图不一致。' >&2; exit 1; }

environment=(
    --rm --init --pull=never --network host --ipc host
    --read-only --tmpfs /tmp
    --user "$(id -u):$(id -g)"
    -e HOME=/tmp -e ROS_LOG_DIR=/tmp/ros -e ROS_DOMAIN_ID=191 -e ROS_LOCALHOST_ONLY=1
    --mount "type=bind,src=$work,dst=/work,readonly"
    --entrypoint /bin/bash
)
image="${L3_NAV_IMAGE:?}"
runner=()

started_bridge=false
started_diagnostics=false
diagnostic_args=()
cleanup() {
    if "$started_bridge"; then
        docker stop --timeout 4 "$(cat "$session/bridge.cid")" >/dev/null 2>&1 || true
    fi
    if "$started_diagnostics"; then
        docker stop --timeout 8 "$(cat "$session/diagnostics.cid")" >/dev/null 2>&1 || true
    fi
}
trap cleanup EXIT

if [[ "$1" == --execute-vendor-mode ]]; then
    runner=(--cidfile "$session/runner.cid")
    environment+=(--label "org.lite3.session=${session##*/}")
    exec 9>/tmp/lite3-nav-loop.lock
    flock -n 9 || { echo '已有一条线路在执行。' >&2; exit 1; }
    ip -4 -o address show dev enP8p1s0 | awk '$4=="192.168.1.103/24"{found=1} END{exit !found}'
    grep -q operator_authorized_mode_switch "$work/velocity_bridge.py"
    diagnostics_root="$session/diagnostics"
    mkdir -p -- "$diagnostics_root"
    diagnostics_dir="$(mktemp -d "$diagnostics_root/route_$(date +%Y%m%d_%H%M%S).XXXXXX")"
    exec > >(tee -a "$diagnostics_dir/navigation.log") 2>&1
    printf 'Nav2 地图 %s\n' "$maps"
    cp -- "$route" "$diagnostics_dir/route.json"
    docker cp wlr722-nav2-runtime:/nav_runtime/nav2_runtime.yaml "$diagnostics_dir/nav2_runtime.yaml"
    can_start || exit 130
    docker run --cidfile "$session/diagnostics.cid" -d --name lite3-nav-diagnostics --stop-signal SIGINT "${environment[@]}" \
        --mount "type=bind,src=$(realpath "$diagnostics_dir"),dst=/diagnostics" "$image" -ec '
        source /opt/ros/humble/setup.bash
        exec bash /work/record_nav_diagnostics.sh /diagnostics/bag
    ' >/dev/null
    started_diagnostics=true
    diagnostic_args=(--snapshot-on-stop)
    printf '导航诊断目录 %s\n' "$(realpath "$diagnostics_dir")"
    can_start || exit 130
    docker run --cidfile "$session/bridge.cid" -d --name lite3-nav-velocity "${environment[@]}" "$image" -ec '
        source /opt/ros/humble/setup.bash
        exec python3 -u /work/velocity_bridge.py --ros-args \
            -p transport_mode:=hardware -p operator_authorized_mode_switch:=true
    ' >/dev/null
    started_bridge=true
    mode=execute
fi

if [[ "$mode" == execute ]]; then can_start || exit 130; fi
docker run "${runner[@]}" -i "${environment[@]}" \
    --mount "type=bind,src=$route,dst=/route.json,readonly" \
    --mount "type=bind,src=$maps,dst=/maps,readonly" "$image" -ec '
        source /opt/ros/humble/setup.bash
        exec python3 -u /work/run_loop.py --loop /route.json --map-dir /maps --mode "$@"
    ' route-runner "$mode" "${resume[@]}" "${diagnostic_args[@]}"
