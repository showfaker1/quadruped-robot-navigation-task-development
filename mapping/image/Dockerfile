FROM lite3-ros2-base:oldboard-repro-20261116
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update -o Acquire::http::Proxy=false -o Acquire::https::Proxy=false && apt-get install -y --no-install-recommends -o Acquire::http::Proxy=false -o Acquire::https::Proxy=false \
    libopencv-dev libpcl-dev pcl-tools libyaml-cpp-dev libgoogle-glog-dev libgflags-dev libeigen3-dev libboost-all-dev libtbb-dev \
    libgl1-mesa-dev libglew-dev libglfw3-dev libegl1-mesa-dev libepoxy-dev libx11-dev libxkbcommon-dev \
    python3-numpy python3-pip ros-humble-pcl-conversions ros-humble-pcl-ros ros-humble-rosbag2-cpp ros-humble-rosbag2-py \
    && rm -rf /var/lib/apt/lists/*
COPY pangolin /tmp/pangolin
RUN cmake -S /tmp/pangolin -B /tmp/pangolin/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local -DBUILD_EXAMPLES=OFF -DBUILD_TOOLS=OFF -DBUILD_TESTS=OFF && \
    cmake --build /tmp/pangolin/build -j2 && cmake --install /tmp/pangolin/build && ldconfig && rm -rf /tmp/pangolin
