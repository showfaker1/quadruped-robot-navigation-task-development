# Jetson ARM64 + Ubuntu 22.04 / ROS 2 Humble, CPU baseline.
# Official image is multi-architecture; Docker chooses linux/arm64 on Jetson.
FROM public.ecr.aws/docker/library/ros:humble-ros-base-jammy@sha256:d9f14e84747bea639a65e00cf871d2c68ae55385d2acf6239614de0cadb41dcc

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    git \
    python3-colcon-common-extensions \
    python3-rosdep \
    && rm -rf /var/lib/apt/lists/*

ARG DEV_UID=1000
ARG DEV_GID=1000
RUN groupadd --gid ${DEV_GID} developer && useradd --uid ${DEV_UID} --gid ${DEV_GID} --create-home --shell /bin/bash developer

# Upstream image already installs /ros_entrypoint.sh and sources ROS on start.
WORKDIR /workspace
CMD ["bash"]
