# 源码复现与校验

[项目首页](../README.md) · [依赖与挂载](dependencies.md) · [导航实现](navigation.md)

## 1. 从仓库回到板上的目录结构

仓库把同一功能放在一起，板上则有多个独立的历史项目。普通文件按 [jetson_layout.json](../tools/jetson_layout.json) 定位。导航运行目录由 [profiles.json](../cli/profiles.json) 和 [workspace.py](../cli/workspace.py) 中的版本名确定。路径均相对于项目根目录和板上原用户的家目录。`cli/` 的内容按 [SHA256SUMS](../cli/SHA256SUMS) 单独管理。

```bash
# 在仓库根目录执行，目标必须是一个不存在的新目录
python3 -B tools/verify_source.py --stage "$HOME/lite3-source-review"
```

此操作只在新目录整理源码，不能覆盖现有目录。不会设置自启动服务、替换板上工程、连接雷达或发送控制指令。整理后的关键位置如下。

```text
lite3-source-review/
├── lite3_projects_hub/launchers/lite3_cli_hub/   # 统一入口
├── lite3_repro_20261116/                        # 基础镜像、雷达配置、通信包
├── lite3_wlr722_slam/                           # 适配和 RViz 依赖
├── lite3_lightning_wlr722_20261130/             # 建图和定位脚本
└── lite3_nav2_20261201/
    ├── rviz/
    └── candidates/                              # 观测、避障、两版导航
```

默认版完整保存 15 个运行文件。实验版单独保存启用全局动态避障所需的 4 个差异文件，另有 13 个文件与默认版同名同内容。工具仅在两份清单中相对路径与 SHA-256 均相同时共享源码。还原时仍生成两个相互独立的完整目录，分别校验 15 和 17 个文件，不使用软链接。不要把仓库中的 `navigation/dynamic/` 直接挂载到板上运行。

还原范围为发布清单中的宿主机文件。补丁、NDT 构建工具和离线测试保留在仓库中，供重建和验证使用。临时目录中没有厂商驱动、镜像、定位库或地图，不能直接用作运行环境。`verify_source.py` 会逐项核对 CLI 和两个导航版本的 SHA-256，并对复制后的字节进行比对。它不会用新哈希替换现有版本清单。

## 2. 只在已有完整工程的板卡接入命令行

先执行 `command -v lite3`。若已有命令，运行 `lite3 projects` 核对目录，保留原入口。在一块具备相同外部工程、尚未安装命令的板卡上，可以将 CLI 安放到长期保留的目录。以下操作需要使用原项目用户，工作目录为克隆的仓库根目录。

```bash
(
  set -eu
  test "$(id -u)" != 0
  python3 -B tools/verify_source.py
  target="$HOME/lite3_projects_hub/launchers/lite3_cli_hub"
  mkdir -p "$(dirname "$target")"
  mkdir "$target"
  cp -a cli/. "$target/"
  bash "$target/install.sh"
)
```

如遇同名目录或已有入口，先查清旧版本来源。安装成功后，在当前终端执行下列命令。

```bash
export PATH="$HOME/.local/bin:$PATH"
lite3 setup
lite3 projects
lite3 image plan
lite3 image verify
```

`setup` 建立地图目录、记录目录与项目绑定。原工程位于其他用户目录时，可在首次配置时用 `lite3 setup --from /path/to/original-home` 指向完整原工程。程序依照绑定清单加载宿主机上的版本，改动 Git 仓库文件不会自动替换当前运行的候选目录。

`lite3 init` 只适用于持有对应原图、原路线且校验一致的板卡。新场地应使用自己的 Lite3 地图备份或重新建图。选好图、准备好定位和避障二进制后执行 `lite3 doctor`，再做在线检查。

## 3. 还原 Lightning-LM 改动

板上记录的上游版本见 [source-revision.txt](../mapping/source-revision.txt)。源文件校验以实际提取的两份 `files.json` 为准。依赖库、编译器和安装目录可能影响二进制哈希。

| 对照工程 | 源码差异 | 校验依据 |
| --- | --- | --- |
| 建图 | [G2P5 帧内栅格投票与边界对齐](../mapping/patches/g2p5-frame-vote.patch) | [4 个文件修改前后摘要](../mapping/patches/files.json) |
| 定位 | [空里程计队列保护和地图位姿、状态、匹配点云发布](../localization/patches/localization.patch) | [7 个文件修改前后摘要](../localization/patches/files.json) |

在独立的上游源码副本上，先核对 `before`，再用 `git apply --check` 检查补丁适配性。原项目建图、定位分别构建，下面以建图为例。请先把 `SRC` 指向自己准备的干净源码副本。

```bash
(
  set -eu
  SRC="$HOME/lightning-mapping-review"
  PATCH="$PWD/mapping/patches/g2p5-frame-vote.patch"
  LIST="$PWD/mapping/patches/files.json"
  check_files() {
    python3 - "$SRC" "$LIST" "$1" <<'PY'
import hashlib, json, pathlib, sys
base, manifest, side = sys.argv[1:]
for rel, pair in json.loads(pathlib.Path(manifest).read_text()).items():
    actual = hashlib.sha256((pathlib.Path(base) / rel).read_bytes()).hexdigest()
    if actual != pair[side]:
        raise SystemExit(f"checksum mismatch: {rel} ({side})")
print("OK", side)
PY
  }
  check_files before
  git -C "$SRC" -c core.autocrlf=false apply --check "$PATCH"
  git -C "$SRC" -c core.autocrlf=false apply "$PATCH"
  check_files after
)
```

检查定位时，换用另一份干净源码，把 `PATCH` 和 `LIST` 改为 `localization/patches/localization.patch` 与同目录的 `files.json`。两个目录中的 `LICENSE.txt` 随上游差异文件保留。此次验证基于板上留存的源文件，并未从上游重新编译 ARM64 库。

[空队列测试源码](../localization/patches/pgo_empty_odom_smoke.cc) 需要对应 C++ 工程。[NDT 候选库构建脚本](../localization/ndt/build_candidate.sh) 依赖定位版源文件、CMake 构建记录和对象文件，要求断网容器及全新输出目录。缺原构建目录时不能单独运行。`0.03` 用于 NDT 的收敛判据，和航点的 30 厘米验收是两个参数。

## 4. 测试与发布说明

```bash
bash tools/check.sh
```

有原始数据归档时才设置下面的变量。两个目录分别指向包含完整点云的宿主机归档和包含原路线的后续代码归档。不要将它们放进 Git。

```bash
LITE3_FULL_ARCHIVE=/path/to/full/home/jetson \
LITE3_CODE_ARCHIVE=/path/to/code/home/jetson \
python3 -B -m unittest discover -s cli/tests
```

- CLI 的 3 个归档测试已改用环境变量，缺少数据时会报告跳过。显式提供错误路径会报错。
- [航点测试](../navigation/continuous/tests/test_handoff.py) 使用模拟停姿和路径，输出的 `handoff_results.json` 只保留在本地。[地面测试](../navigation/dynamic/tests/test_ground.py) 构造倾斜、稀疏、退化及有凸起的场景。
- 代码归档对部分 Windows 文本统一使用 LF。两个导航运行版本保持原始字节。CLI 清单按当前发行文件生成，排除了原始终端输出。
- 修改受校验的运行文件时，应新建候选目录，对照实际差异并重新验证。版本清单和目录绑定应跟随审查过的版本一起更新。
