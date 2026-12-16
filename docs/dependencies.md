# 部署依赖与宿主机挂载

[项目首页](../README.md) · [导航实现与停车诊断](navigation.md)

这份源码快照适合复盘，也能接入已经具备运行环境的 Jetson。**新板仅克隆仓库，还缺厂商雷达驱动、建图和定位程序、部分镜像构建材料，以及自己的地图和路线。** 先看要验证哪一层，避免在没有雷达驱动时反复调整 Nav2 参数。

| 想验证的内容 | 最少需要准备 |
| --- | --- |
| 阅读命令、查看镜像计划 | Python 3.10+、PyYAML、本仓库的 `cli/` |
| 在无设备环境下编译通信包 | ARM64 Docker 主机、基础镜像、两个通信工作区 |
| 建图 | 雷达和 IMU、万集驱动、SLAM 镜像、匹配的 G2P5 工程、可写的建图目录 |
| 地图定位和 RViz | 驱动、Lightning 定位安装目录、匹配的 NDT 库、完整地图、状态观测代码。显示窗口另需 GUI 镜像及 X11 |
| 检查路线 | 定位、运动主机状态、TF、C++ 避障程序、Nav2 镜像、选中的运行版本及对应路线 |

## 1. 三种路径分别放什么

- **仓库目录** 按功能归档源码，例如 [navigation/continuous](../navigation/continuous/)。
- **宿主机目录** 是 Jetson 上实际存文件的地方。`lite3 setup` 在当前用户家目录下建立 `lite3_projects_hub` 的管理目录和项目绑定记录，代码仍留在各项目目录。
- **容器目录** 只在容器内使用。比如同一份导航代码，在 Nav2 容器里挂到 `/nav_runtime`，在任务运行容器里挂到 `/work`。两处都只读。程序重新加载后即可读取宿主机上的改动，改过的受校验文件还要重新核验版本。

下文用 `HUB` 表示 `$HOME/lite3_projects_hub`。项目绑定由 [workspace.py 的 bindings()](../cli/workspace.py) 解析。它优先使用已有的项目目录或链接，找不到时回查原工程布局。**`lite3 setup --from` 应指向含原项目的用户家目录。** 本仓库按功能重新分组，直接传入仓库根目录会找不到组件。

| 绑定名 | 仓库提供的材料 | 宿主机预期位置或关系 |
| --- | --- | --- |
| `radar` | [平台雷达配置](../platform/wlr722_run/) | `HUB/02_lidar/wlr722_run` |
| `runtime` | [点云适配工具](../perception/runtime/) | `HUB/03_slam/fast_lio2/runtime`。保留了原项目目录名 |
| `light` | [建图和定位脚本](../mapping/) | `HUB/03_slam/lightning_lm`，另需 `driver_ws` 和定位安装目录 |
| `trial` | [G2P5 源码校验清单](../mapping/fine_resolution/) | `light/fine_resolution/g2p5_frame_vote_20261130-180111-705758472`，目录下还需 `integration_clone` |
| `viewer` | [地图发布器](../viewer/) | `light/saved_view_20261130_173656` |
| `nav` | [导航主目录](../navigation/) | `HUB/05_navigation/nav2_humble`，含打点脚本、`rviz` 和 `candidates` |
| `review` | [状态与位姿观测](../localization/review/) | `nav/candidates/20261207_low_speed_global_obstacle_419dfba5/field_review.W4HMh9` |
| `obstacle` | [C++ 点云处理](../perception/obstacle/) | `nav/candidates/20261207_cpp_obstacle.pR3XVt`，运行时读取 `build/obstacle_cloud_cpp` |

版本目录还有两项固定映射，注意保留 `runtime` 这一层。

| 仓库源目录 | Jetson 上相对于 `nav/candidates/` 的版本目录 |
| --- | --- |
| [continuous/](../navigation/continuous/) | `20261214_continuous_fa4e90dc/` |
| [dynamic/](../navigation/dynamic/) | `20261215_ground_nav.wL5yBhAt/`，包含同级 `dynamic.launch.py` 和 `runtime/` |

普通文件的原工程路径见 [jetson_layout.json](../tools/jetson_layout.json)。导航版本依据 [profiles.json](../cli/profiles.json) 自动展开，[源码还原说明](source.md) 解释了共享文件的处理。首次接入前先运行 `python3 -B cli/main.py projects` 查看实际解析结果。路径确认后再建立绑定。`HUB/05_navigation/cli_projects.json` 记录解析后的路径。接入后移动项目、改变链接指向或转换脚本换行符，都可能触发路径或 [SHA-256 校验](../cli/profiles.json) 失败。优先核对文件版本和内容，再决定是否重新集成。

## 2. 镜像与外部依赖

宿主机使用 Linux ARM64、Docker、Bash、系统 Python 3.10+ 和 `python3-yaml`，项目用户需有 Docker 使用权限。ROS 2 Humble 及其编译和运行库放在容器中。基础镜像面向 Ubuntu 22.04 ARM64，按 CPU 环境构建。下列检查不会启动项目节点。

```bash
uname -m
/usr/bin/python3 -B -c 'import sys, yaml; print(sys.version, yaml.__version__)'
docker version
python3 -B cli/main.py image plan
```

预期架构为 `aarch64`，Docker 应同时返回客户端和服务端信息。`image plan` 只打印标签和继承关系。

| CLI 使用的镜像 | 构建材料 | 需要另行核对 |
| --- | --- | --- |
| `lite3-ros2-base:oldboard-repro-20261116` | [基础 Dockerfile](../platform/base/Dockerfile) | 从固定摘要的 ROS Humble Jammy 基础镜像构建，安装 colcon、rosdep 和 C++ 编译工具 |
| `lite3-lightning-wlr722:humble` | [SLAM Dockerfile](../mapping/image/Dockerfile) | 需要在构建上下文下另备 `pangolin/` 源码。镜像含 PCL、OpenCV、Eigen、ROS 点云依赖等，Lightning 程序另由宿主机挂载 |
| `lite3-nav2:from-zero-20261201` | [Nav2 Dockerfile](../navigation/Dockerfile) | 基于同一基础镜像安装 Navigation2 与 bringup。依赖检查还会核对 rosbag2、RPP、NavFn、TF 等 |
| `lite3-wlr722-rviz-capture:humble` | [GUI 构建参考](../perception/view-tools/rviz-doc/Dockerfile) | 该文件依赖 `lite3-wlr722-rviz2:humble` 父镜像，仓库未提供父镜像构建材料。需要另备同源 GUI 环境并核实 RViz、xauth 和 xdpyinfo |

[万集编译环境](../platform/wlr722_env/Dockerfile) 额外安装 yaml-cpp 和 libpcap，供驱动开发参考。它不在 CLI 核验的四个镜像内，也没有内置厂商 SDK。

**新环境构建示例**　在仓库根目录执行，先确认不会覆盖同名在用镜像。以下命令仅覆盖基础和 Nav2 两个镜像。已有部署的板卡可直接跳到镜像检查。

```bash
docker build -t lite3-ros2-base:oldboard-repro-20261116 platform/base
docker build -t lite3-nav2:from-zero-20261201 navigation
```

[SLAM 镜像构建脚本](../mapping/build_image.sh) 和 [Lightning 编译脚本](../mapping/build_workspace.sh) 保留原工程目录约定。使用前先检查工作目录、Docker 配置目录和源码挂载。普通 `colcon build` 只会编译工作区中存在的包。[源码版本记录](../mapping/source-revision.txt) 可作为比对线索，仓库没有包含完整的 Lightning 上游及定制源码。

四个镜像备齐后运行 `python3 -B cli/main.py image verify`。[核验脚本](../cli/docker/inspect_existing.sh) 检查 ARM64 架构、基础镜像层是否一致，随后用无网络、无设备、无项目挂载的临时容器检查 ROS 包和 Python 导入。只改镜像标签无法解决基础层或依赖缺失。

## 3. 容器启动时的挂载

以下为实际启动脚本中的核心挂载。表内箭头左边是宿主机来源，右边是容器内路径。源码和已保存地图通常以只读方式挂入，日志和新录制的数据写到单独目录。

| 阶段 | 只读挂载 | 可写输出 |
| --- | --- | --- |
| [生成建图参数](../cli/launch/mapping.sh) | `light/live → /assets`，`light/offline/run-20261130_2 → /test-template` | 本次建图记录 → `/run-data` |
| [在线建图](../mapping/live/live_inside.sh) | `light/driver_ws → /workspace`，`radar → /radar`，`runtime → /runtime`，`trial/integration_clone → /lightning`，`light/live → /lightning/live` | `/run-data`，以及驱动目录内单独挂入的 `Log` |
| [在线定位](../cli/launch/localization.sh) | `light → /lightning`，定位安装目录 → `/lightning/install`，驱动与雷达配置同上，所选地图数据目录 → `/map` | 本轮定位日志 → `/output`，驱动日志单独挂载 |
| [底盘与定位观测](../cli/launch/review.sh) | `review → /review` | 本轮采样目录 → `/review-data` |
| [地图显示与航点](../cli/launch/waypoints.sh) | `viewer → /viewer`，完整地图记录 → `/saved`，RViz 配置 → `/waypoints.rviz`，单独挂入标记脚本和已选路线 | 打点模式下航点目录 → `/recorded_waypoints` |
| [前向局部避障](../cli/launch/obstacle.sh) | `obstacle/build/obstacle_cloud_cpp → /work/obstacle_cloud_cpp` | 不写项目源码 |
| [Nav2 服务](../cli/services.py) | 版本内 `runtime → /nav_runtime`，地图数据目录 → `/maps`，动态版额外挂入 `/dynamic.launch.py` | 临时运行目录 |
| [任务与录包](../cli/field.sh) | 版本内 `runtime → /work`，路线快照 → `/route.json`，地图数据目录 → `/maps` | 诊断快照 → `/diagnostics`，[全程录包](../cli/recorder.py)独立挂到 `/data` |

宿主机的 `HUB/07_maps` 分开保存 `runs`、`catalog`、`waypoints` 和 `backups`。`HUB/logs/lite3` 保存服务日志，`HUB/05_navigation/records` 保存导航任务记录，`HUB/var/lite3` 保存运行状态。备份地图时一并保存路线，避免只复制二维图片后丢失定位数据。

## 4. 按阶段核对，定位缺失项

### A. 通信包与底盘状态

[被动状态工作区](../communication/status_ws/) 和 [单次控制工作区](../communication/control_ws/) 是独立的 Python ROS 包。下面的容器只读挂入源码，在临时目录编译并列出入口，不连接底盘。两个路径是本例的独立挂载约定。

```bash
docker run --rm --network none --pull=never \
  --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$PWD/communication/status_ws:/status_ws:ro" \
  -v "$PWD/communication/control_ws:/control_ws:ro" \
  --entrypoint /bin/bash lite3-ros2-base:oldboard-repro-20261116 -ec '
    source /opt/ros/humble/setup.bash
    mkdir -p /tmp/check
    cd /tmp/check
    colcon build --base-paths /status_ws/src /control_ws/src
    source install/setup.bash
    ros2 pkg executables lite3_passive_status
    ros2 pkg executables lite3_one_shot_control
  '
```

预期看到 `observer` 和 `controller`。导航任务直接使用 [observe.py](../localization/review/observe.py) 接收底盘状态并生成腿部里程计，使用 [velocity_bridge.py](../navigation/continuous/runtime/velocity_bridge.py) 转发受控速度。不要同时启动争用 UDP 43897 的独立状态接收器。移植前应核对底盘上报目标、主机绑定地址、数据包格式和协议版本。

### B. 雷达、建图及定位二进制

1. **万集驱动**。另备授权的 WLR-722 ROS 2 SDK 和兼容的 ARM64 编译产物。检查 `light/driver_ws/install/setup.bash`、`install/vanjee_lidar_sdk/lib/vanjee_lidar_sdk/vanjee_lidar_sdk_node` 及 `src/ROS_SDK/vanjee_lidar_sdk/Log` 挂载点。用 `ip -br -4 addr` 确认网卡，启动前用 `ss -lun 'sport = :3001'` 检查端口。建图和定位脚本均校验固定网卡与地址，移植时要与 [config.yaml](../platform/wlr722_run/config.yaml) 一起核对。两者都启动雷达驱动，应分时运行。
2. **建图程序**。`trial/integration_clone` 需包含受校验的 G2P5 源码、`install/setup.bash`、`run_slam_online` 和 `liblightning.libs.so`。脚本分别核对四个源文件和两项编译产物的摘要。新编译产物有可能与已有摘要不同，须先确认源码差异和构建环境。保留 [offline/run-20261130_2](../mapping/offline/run-20261130_2/) 的固定目录名，里面的 YAML 是建图参数模板。
3. **定位程序**。默认优先读 `light/install_map_match`，否则读 `light/install`。需有 `setup.bash`、`lightning/lib/lightning/run_loc_online` 和配套库。默认 NDT 参数为 `0.03`，同时核对 [原运行库清单](../mapping/live/ndt_runtime_20261206_8d412a3a/runtime.sha256) 和 [候选库清单](../mapping/live/ndt_runtime_20261206_8d412a3a/candidate.sha256)。清单只保存摘要，需另备相应二进制。定位脚本的 `0.1` 分支使用原版库，`doctor` 仍会核验候选库。
4. **避障程序**。`obstacle_cloud_cpp` 需要 C++17、ament_cmake、rclcpp、rcl_interfaces、sensor_msgs、tf2 和 tf2_ros。可在已加载 Humble 环境且具备这些开发包的 ARM64 编译容器中，将 [obstacle/](../perception/obstacle/) 挂为可写工作目录，执行下面的命令。输出保留在该工作目录的 `build/` 下。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
test -x build/obstacle_cloud_cpp
```

### C. 完整地图与断网核验

新板没有历史实验室数据时，`lite3 init` 无法凭空生成示例地图。使用自己完成的建图记录，或导入来自可信来源的完整 Lite3 地图包。[地图校验](../cli/mapdata.py) 要求每条完整建图记录至少包含以下内容。

```text
<记录名>/
├── lightning-live.yaml
└── data/
    ├── path_*.txt
    └── <记录名>/
        ├── map.yaml
        ├── map.pgm
        ├── global.pcd
        ├── index.txt
        └── <索引列出的各分块>.pcd
```

`lightning-live.yaml` 的 `system.map_path` 应指向 `data/<记录名>`。路线绑定二维地图的 SHA-256、`map` 坐标系和闭环起点。切图后应重新核对所选路线。

工作区接入、镜像就绪且已选地图后，依次运行 `lite3 map info`、`lite3 route list` 和 `lite3 doctor`。若还要核对动态版本，另运行 `lite3 doctor --dynamic`。[doctor.py](../cli/doctor.py) 断网检查挂载、动态库、版本清单及地图读取。有路线时还会调用运行程序的路线解析器。没有路线时只检查环境，打点后需再检查一次。通过这一步仍未验证雷达回波、定位效果或运动控制。

### D. 现场只读复核

在线服务已由现场人员启动时，使用 `lite3 status` 读取短时采样。[probe.py](../cli/probe.py) 会显示接收频率、最大间隔和最近一次接收时间。沿下面的顺序查找最早缺失的数据。

1. `/rslidar_points` 和 `/vanjee_lidar_imu_packets` 有连续数据，点云非空。查看 [wlr_adapter_fast.py](../mapping/live/wlr_adapter_fast.py) 输出的 `/wlr722/fastlio_points`。原始点云订阅使用 RELIABLE，需核对驱动发布端 QoS。
2. 初始化定位后确认 `/lightning/map_localization`、`/nav_readonly/leg_odom`、`/nav_readonly/map_anchor` 和 `map → nav_review_odom → nav_review_base → vanjee_lidar` 变换链。RViz 还需要有效的 `DISPLAY` 和 X11 授权。
3. 准备导航环境后核对 `/lite3_nav/obstacle_cloud`，动态版再查 `/lite3_nav/global_obstacles`。`lite3 nav check` 用于检查路径和底盘状态，未启动速度桥。转向、碰撞保护和验证边界参见[导航说明](navigation.md)。

建图用 ROS 域 188，定位、打点和导航用域 191。在线容器一般共用宿主网络，并设置 `ROS_LOCALHOST_ONLY=1`。Windows 上另开一个 ROS 终端，即使域号相同也可能看不到这些话题。优先从 Jetson 上的对应容器检查。
