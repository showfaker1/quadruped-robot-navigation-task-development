# Quadruped Robot Navigation Task Development

**Lite3 四足机器人导航任务开发** · NVIDIA Jetson · ROS 2 Humble · WLR-722 · Lightning-LM · Nav2

A modular navigation stack for a Lite3 quadruped. The Jetson runs LiDAR mapping, localization, route planning, continuous heading control and mission recording. The operator selects one active map and a route through the `lite3` command line.

[离线验证](#离线验证) · [部署与挂载](docs/dependencies.md) · [导航逻辑与故障诊断](docs/navigation.md) · [源码复现与校验](docs/source.md)

## 默认导航

**默认使用 12 月 14 日连续转向版**（`20261214_continuous_fa4e90dc`）。2026 年 12 月 15 日实机记录对应此版本。15 个运行文件与该次实机记录清单逐一匹配。完整技术路线为 Lightning-LM 在线 NDT 定位、NavFn A* 静态全局规划、前向 180° 局部避障、RPP 路径跟踪和连续转向。

| 操作 | 说明 |
| --- | --- |
| `lite3 nav default` | 不启动容器，核对默认版本的 15 个文件及其 SHA-256 |
| `lite3 status --fast` | 分别显示默认配置与正在运行的容器实际挂载 |
| `lite3 nav start` | 完成定位后准备默认导航环境，不发运动指令 |
| `lite3 nav start --dynamic` | 仅显式指定时使用全局动态重规划实验版，不会修改下次默认值 |

12 月 15 日的实机验证**分两段完成**。3 号点因预测碰撞停车，复检续跑后 7 号点一次连续掉头通过，最后返回起点，误差 10.42 cm、4.68°。[现场验证范围与版本依据](docs/field-validation.md)

## 这个项目能做什么

在亚克力板搭载的 Jetson 上，操作人员可以建图、保存和切换场地，在 RViz 中标记巡检点，检查分段路径，再决定是否执行任务。每张地图有自己的路线和默认选择。原实验室示例叫 `lab01`，路线 `patrol01` 从 1 号点依次走到 14 号点，再回到 1 号点。换场地后可以自行建图和命名路线，程序对各航点使用相同规则。

本仓库以 **2026-12-16 板上源码**为基准，按模块整理。提供通信包、镜像构建文件、点云适配、建图及定位补丁、两个 Nav2 运行版本、地图管理工具和离线测试。现场地图、巡检路线、原始录包、登录凭据、厂商 SDK、Docker 镜像和 ARM64 编译产物均未随库发布。**只有本仓库时，先做离线验证。** 新板部署还需准备[外部依赖](docs/dependencies.md)。

## 系统如何工作

```mermaid
flowchart TD
    UI["操作员 · lite3 CLI"] --> CAT["活动地图与路线"]
    UI --> TASK["任务预检和录包"]
    L["WLR-722 · 点云与 IMU"] --> AD["驱动和时间适配"]
    AD --> MAP["Lightning-LM 建图"]
    MAP --> CAT
    CAT --> LOC["NDT 地图定位"]
    AD --> LOC
    LOC --> TF["对齐地图位姿、TF 和腿部里程计"]
    DOG["Lite3 运动主机"] -->|UDP 状态| OBS["只读状态观测"]
    OBS --> TF
    TF --> TASK
    CAT --> PLAN["NavFn A* 全局路径"]
    TASK --> PLAN
    AD --> PC["前向 180° 避障点云"]
    PC --> LOCAL["局部代价地图"]
    PC -. 实验版地面过滤 .-> PLAN
    PLAN --> CTRL["RPP 跟踪和终点连续转向"]
    LOCAL --> CTRL
    CTRL --> BR["受控速度桥"]
    BR -->|UDP 指令| DOG
```

- **底层环境**。ROS 2 和共用依赖放进基础镜像，导航、定位和可视化按需使用独立镜像。源代码、配置和数据保存在宿主机，通过 Docker 挂载使用。
- **定位与里程计**。地图坐标用于衡量离目标还有多远。腿部里程计用于衡量短时间内机身移动了多少。两者按时间戳配对，便于区分定位修正和实际运动估计。
- **规划与控制**。NavFn 负责搜索可行路径。RPP 根据前视点跟踪路径，接近航点后减速。到点站稳后，程序依据下一段可行路径的出发方向控制连续转向。
- **任务层**。命令行管理活动地图、路线、容器状态、任务快照和录包。准备 Nav2 与真正允许速度输出分开执行。

## 代码从哪里读

| 模块 | 先看这些文件 | 负责的工作 |
| --- | --- | --- |
| 统一入口 | [CLI 参数](cli/main.py) · [工作区](cli/workspace.py) · [服务](cli/services.py) | 命令分发、目录绑定、容器及版本检查 |
| 通信 | [状态接收](communication/status_ws/src/lite3_passive_status/lite3_passive_status/observer.py) · [单次控制](communication/control_ws/src/lite3_one_shot_control/lite3_one_shot_control/controller.py) | 早期独立 ROS 2 通信包，供协议和接口复盘 |
| 基础环境 | [ROS 2 基础镜像](platform/base/Dockerfile) · [雷达配置](platform/wlr722_run/config.yaml) | ARM64 环境、雷达接入与网络参数 |
| 地图构建 | [适配器](mapping/live/wlr_adapter_fast.py) · [G2P5 补丁](mapping/patches/) · [建图入口](cli/launch/mapping.sh) | 点云适配、栅格更新、地图输出 |
| 在线定位 | [定位补丁](localization/patches/) · [位姿观测](localization/review/observe.py) · [腿部历史](localization/review/leg_history.py) | 雷达匹配位姿、坐标对齐和时序诊断 |
| 地图管理 | [登记与切换](cli/catalog.py) · [完整性检查](cli/mapdata.py) · [迁移](cli/portable.py) | 活动图、默认路线、备份与恢复 |
| 导航控制 | [任务循环](navigation/continuous/runtime/run_loop.py) · [航点交接](navigation/continuous/runtime/waypoint_handoff.py) · [转身保护](navigation/continuous/runtime/terminal_turn_guard.py) | 进点、停稳、出段朝向、回到起点 |
| 避障 | [C++ 局部点云](perception/obstacle/obstacle_cloud.cpp) · [实验版地面过滤](navigation/dynamic/runtime/ground_filter.py) | 前向点云和全局障碍标记 |
| 显示与记录 | [RViz](navigation/rviz/waypoints.rviz) · [地图发布](viewer/publisher.py) · [任务](cli/mission.py) · [录包](cli/recorder.py) | 打点、可视化、运行记录和结果 |

## 离线验证

在 Ubuntu 22.04 或兼容的 WSL Linux 环境中，准备 Python 3.10 以上版本、Bash、Git、PyYAML 和 NumPy。私有仓库需要先取得读取权限。以下命令不连接底盘，不安装 ROS 2，不启动 Docker 容器。

```bash
git clone https://github.com/showfaker1/quadruped-robot-navigation-task-development.git
cd quadruped-robot-navigation-task-development
sudo apt-get install -y python3 python3-yaml python3-numpy
bash tools/check.sh
bash cli/lite3 --help
```

`tools/check.sh` 校验 CLI 清单、两份 Nav2 版本清单和 RViz 图层，检查 Python、Shell、XML、YAML，再跑命令行测试、转向用例和地面过滤测试。Windows 已安装 Python 和 PyYAML 时，可在 PowerShell 先运行 `python -B tools/verify_source.py`。

| 验证内容 | 本次离线结果 |
| --- | --- |
| 两版导航运行文件 | 默认版 15/15，实验版 17/17 与板上清单一致 |
| CLI 测试 | 普通环境 86 项通过，3 项依赖现场归档而跳过。指定本地归档后 89 项通过 |
| 转向与路径几何 | 17 个交接用例、2,000 组前视点计算通过 |
| 地面过滤 | 7 项合成点云测试通过 |
| Lightning-LM 补丁 | 分别应用到板上保存的源文件副本后，4 个建图文件和 7 个定位文件的 SHA-256 一致 |

这些结果覆盖源码、离线逻辑及部分真实归档，不代表实机整圈通过。本次整理没有启动机器狗或重跑导航。

## 在已部署的 Jetson 上使用

首次接手时先看[依赖与目录绑定](docs/dependencies.md)。已有 `lite3` 命令的板卡直接从下面的状态检查开始。没有安装入口但具备对应工程和镜像时，按[接入说明](docs/source.md)安装。使用有 Docker 权限的普通用户。RViz 需要本地图形桌面或可用的 X11 转发。

### 1. 查看系统与当前路线

```bash
lite3 projects
lite3 nav default
lite3 image plan
lite3 status --fast
lite3 map list
lite3 map info
lite3 route list
```

`projects` 显示真实目录与运行版本，`status --fast` 跳过话题采样。需要检查实际数据时运行 `lite3 status`。`image verify` 在断网容器内检查镜像。已激活有效地图后运行 `lite3 doctor` 检查运行库与挂载，实验版另用 `lite3 doctor --dynamic`。

### 2. 新场地建图与打点

已有可用地图和路线时跳至第 3 步。以下以新场地 `lab02` 为例，建图和停止是两个不同时间执行的动作。

| 顺序 | 命令 | 操作与结果 |
| --- | --- | --- |
| 1 | `lite3 mapping -n lab02` | 开始建图。检查雷达安装高度，换支架后用 `--height` 指定实测米数。`-s` 不开 RViz，`-b` 保存后不自动激活 |
| 2 | `lite3 stop_mapping` | 完成采集后再运行。检查输出，成功后登记地图 |
| 3 | `lite3 map info lab02` | 核对地图。若之前选了 `-b`，再执行 `lite3 map use lab02` |
| 4 | `lite3 points patrol02` | 在 RViz 选择 **Publish Point**，按顺序点击至少两个不同的可行走位置。关闭窗口后自动补上回程 |
| 5 | `lite3 route use patrol02` | 设为当前地图的默认路线 |
| 6 | `lite3 route preview patrol02 -o "$HOME/patrol02.html"` | 离线检查航点顺序。图上直线仅表示顺序，实际路径以规划结果为准 |

### 3. 定位、点云与规划预检

```bash
lite3 localization
```

机器狗保持站稳。在 RViz 选择 **2D Pose Estimate**，从机身实际位置向狗头方向拖动。确认橙色回波与固定墙面重合，蓝色机身位置和朝向与现场一致。然后选择一种模式。

| 模式 | 准备命令 | 全局与局部的区别 |
| --- | --- | --- |
| [默认连续转向](navigation/continuous/runtime/nav2_runtime.yaml) | `lite3 nav start` | 全局使用静态地图，局部使用前向 180° 点云 |
| [动态避障实验版](navigation/dynamic/runtime/nav2_runtime.yaml) | `lite3 nav start --dynamic` | 额外把过滤后的障碍写入全局代价地图，让 NavFn 有机会重新规划。局部仍保留点云保护 |

两种模式选一。切换前先结束任务并核对机身已停，再用 `lite3 down` 关闭当前环境，重新定位。只看青色障碍点云可在定位后运行 `lite3 obstacles`。准备命令不启动速度桥。

```bash
lite3 nav check
```

此处检查的是当前选中路线。举例，`lab01` 对应 `patrol01`，新建的 `lab02` 对应 `patrol02`。预检会检查定位、TF、底盘和规划，规划成功只反映当时的路况。

### 4. 现场执行、停车与复盘

**下列执行命令可能使机器狗运动。** 仅限已经具备环境并完成预检的现场操作人员使用。确认站姿、实际位置和朝向正确，门已固定，路线及折返扫过的前后区域清空，手柄急停可随时使用。前向 180° 存在后方盲区。

| 动作 | 示例 | 预期行为 |
| --- | --- | --- |
| 启动任务 | `lite3 nav run patrol01` | 显式给出活动地图下的路线名，现场再次确认后开始录包并执行。保持终端打开 |
| 中途停止 | `lite3 nav stop` | 在另一终端请求停车并核对速度桥，现场确认机身停止 |
| 分段预检 | `lite3 nav check patrol01 --resume 7` | 检查能否从当前位置接回第 7 点。分段执行另需明确发起，不能计为全自动整圈 |
| 结束环境 | `lite3 down` | 任务结束且机身已停后关闭本工具启动的相关容器。建图另用 `stop_mapping` |

任务保存在 `~/lite3_projects_hub/05_navigation/records/`。先看 `result.json` 中的 `success`、`route_finished` 和可能的 `error`，再按 `mission.json`、`route.json`、`check.log` 与录包复盘。记录内容取决于任务进入的阶段。遇到异常先在现场接管，不能用 SSH 断开或 UDP 发送成功推断机身已停。

## 到点和掉头如何判断

所有点先按 **12 cm** 靠近目标。机身在 **0.30 s** 内满足停稳要求后，程序获取能与 TF、腿部里程计时间配对的定位，随后根据下一段可行路径确定单一朝向。终点回到起点时使用保存的起步朝向。转向时持续计算角度误差，最终按 **30 cm、0.25 rad（约 14.3°）** 验收。转身中的位移、碰撞、断流和发包后无运动反馈仍有独立保护。

例如到 7 号点后需要掉头，先看日志停在进点、转向中还是最终验收。若腿部位移小而地图修正持续增大，应核对同时间戳的定位与里程计。详细字段和控制流程见[导航实现说明](docs/navigation.md)。

## 地图的切换和备份

运行中不要切换地图。活动图和上一次选择保存在 `~/lite3_projects_hub/07_maps/catalog/` 下的 `active` 与 `previous`。地图和路线作为一组迁移。以下命令按需选择。

| 用途 | 命令 |
| --- | --- |
| 选择已有地图 | `lite3 map use lab01` |
| 回到上一次选择 | `lite3 map back` |
| 导出指定图和路线 | `lite3 map pack lab01 -o "$HOME/lab01.zip"` |
| 导入自己的可信备份，暂不激活 | `lite3 map unpack "$HOME/lab01.zip" -n lab01_copy -b` |
| 检查导入结果 | `lite3 map info lab01_copy` |

## 常见问题

| 现象 | 第一项检查 |
| --- | --- |
| RViz 只有底图和粉色点 | `lite3 status` 检查定位和状态。橙色为 `/lightning/map_localization_scan`，青色为 `/lite3_nav/obstacle_cloud`，需要各自的数据与有效 TF |
| 橙色有一整圈，青色只有前半圈 | 两套点云用途不同，局部避障设置为前向 180° |
| 地图跳动但机身不动 | 比较 `/nav_readonly/leg_odom`、`/lightning/map_localization` 和 `/tf` 的时间与位置，确认是否属于地图修正 |
| 速度已发出但机器狗没有迈步 | 对照底盘状态、实际控制权、指令发送与腿部位移。先保留记录，避免反复发令 |
| 容器同名冲突或 UDP 3001 被占用 | 查看 `lite3 status --fast`、`docker ps -a` 和 `ss -lunp`。先确认占用者及任务状态，避免重复启动 |
| 校验失败 | 比较 [profiles.json](cli/profiles.json) 与实际挂载的候选目录。检查换行、路径和版本混用，保留原始校验记录 |

## 维护与资料边界

上游项目包括 [ROS 2](https://github.com/ros2/ros2)、[Navigation2](https://github.com/ros-navigation/navigation2) 和 [Lightning-LM](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics)。涉及 Lightning-LM 的差异文件附有[上游许可](mapping/patches/LICENSE.txt)。第三方组件按各自许可使用。本仓库没有为全部代码统一授予新的开源许可。
