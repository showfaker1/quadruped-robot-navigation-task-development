#!/usr/bin/env bash
set -euo pipefail
root="$HOME/lite3_lightning_wlr722_20261130"
export DOCKER_CONFIG="$HOME/lite3_repro_20261116/docker_cli"
docker run --rm --network none --user "$(id -u):$(id -g)" -e HOME=/tmp -e MAKEFLAGS=-j2 -e CMAKE_BUILD_PARALLEL_LEVEL=2 --mount "type=bind,src=$root,dst=/lightning" -w /lightning lite3-lightning-wlr722:humble bash -c 'source /opt/ros/humble/setup.bash && colcon build --packages-select lightning --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release'
