#!/usr/bin/env bash
set -eo pipefail

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
base=lite3-ros2-base:oldboard-repro-20261116
image=lite3-nav2:from-zero-20261201

if ! docker image inspect "$base" >/dev/null 2>&1; then
  printf '本机缺少自建基础镜像 %s\n' "$base" >&2
  exit 1
fi

export DOCKER_BUILDKIT=0
exec docker build --pull=false --network=host --tag "$image" "$project_dir"
