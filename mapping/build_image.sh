#!/usr/bin/env bash
set -euo pipefail
cd "$HOME/lite3_lightning_wlr722_20261130/image"
export DOCKER_CONFIG="$HOME/lite3_repro_20261116/docker_cli"
docker build --network host --progress=plain --build-arg http_proxy= --build-arg https_proxy= --build-arg HTTP_PROXY= --build-arg HTTPS_PROXY= -t lite3-lightning-wlr722:humble .
