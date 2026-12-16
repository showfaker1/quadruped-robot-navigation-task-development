"""A user-owned project workspace. Only the importer knows the historic directory names."""

import os
from pathlib import Path
import hashlib
import subprocess
from catalog import read, write, require

APP = Path(__file__).resolve().parent
LAUNCH = APP / "launch"
BASE_IMAGE = "lite3-ros2-base:oldboard-repro-20261116"
SLAM_IMAGE = "lite3-lightning-wlr722:humble"
GUI_IMAGE = "lite3-wlr722-rviz-capture:humble"
NAV_IMAGE = "lite3-nav2:from-zero-20261201"
FIXED = "20261214_continuous_fa4e90dc"
DYNAMIC = "20261215_ground_nav.wL5yBhAt"
PROFILES = read(APP / "profiles.json")
TRIAL = Path("fine_resolution/g2p5_frame_vote_20261130-180111-705758472")
LEGACY_SCRIPT = TRIAL / "field_trial/start_g2p5_trial.sh"


def navigation_profile(dynamic=False):
    """A new session always uses the field-tested profile unless explicitly overridden."""
    return DYNAMIC if dynamic else FIXED


def legacy(home):
    light = home / "lite3_lightning_wlr722_20261130"
    nav = home / "lite3_nav2_20261201"
    return dict(
        light=light,
        trial=light / TRIAL,
        radar=home / "lite3_repro_20261116/wlr722_run",
        runtime=home / "lite3_wlr722_slam/runtime",
        viewer=light / "saved_view_20261130_173656",
        review=nav / "candidates/20261207_low_speed_global_obstacle_419dfba5/field_review.W4HMh9",
        obstacle=nav / "candidates/20261207_cpp_obstacle.pR3XVt",
        nav=nav,
    )


def checked_path(p):
    require(
        p.is_absolute() and not any(ch in str(p) for ch in '\n\r,"'), f"路径不能用于 Docker 挂载 {p}"
    )
    return p.resolve()


def bindings(home):
    hub = home / "lite3_projects_hub"
    old = legacy(home)

    def project(key, rel):
        link = hub / rel
        return checked_path(link if link.is_symlink() or link.exists() else old[key])

    light = project("light", "03_slam/lightning_lm")
    nav = project("nav", "05_navigation/nav2_humble")
    return dict(
        light=light,
        nav=nav,
        radar=project("radar", "02_lidar/wlr722_run"),
        runtime=(
            project("runtime", "03_slam/fast_lio2") / "runtime"
            if (hub / "03_slam/fast_lio2").is_dir()
            else old["runtime"]
        ),
        trial=light / TRIAL,
        viewer=light / old["viewer"].name,
        review=nav / old["review"].relative_to(old["nav"]),
        obstacle=nav / old["obstacle"].relative_to(old["nav"]),
    )


class Workspace:
    """Add one catalog to the existing hub. Never copy projects or rewrite hub links."""

    def __init__(self, home):
        self.home = home.resolve()
        self.root = self.home / "lite3_projects_hub"
        self.state = self.root / "var/lite3"
        self.data = self.root / "07_maps"
        self.maps = self.data / "catalog"
        self.runs = self.data / "runs"
        self.waypoints = self.data / "waypoints"
        self.backups = self.data / "backups"
        self.records = self.root / "05_navigation/records"
        self.logs = self.root / "logs/lite3"
        self.config = self.root / "05_navigation/cli_projects.json"
        self.legacy_home = self.home
        conf = None
        if self.config.exists():
            conf = read(self.config)
            require(conf.get("format") == "lite3-hub/1", "项目配置版本不匹配。")
            self.legacy_home = checked_path(Path(conf["legacy_home"]))
        found = bindings(self.legacy_home)
        self.bindings = {k: str(checked_path(v)) for k, v in found.items()}
        if conf is not None:
            require(
                conf["projects"] == self.bindings, "项目原始路径发生变化，请先核对 " + str(self.config)
            )
        for key, path in self.bindings.items():
            setattr(self, key, Path(path))
        self.versions = self.nav / "candidates"
        self.obst = self.obstacle

    def setup(self, src=None):
        original = checked_path(src or self.legacy_home)
        require(original.is_dir(), "请指定含原项目的宿主目录。")
        require(not self.config.exists() or original == self.legacy_home, "已接入其他来源。")
        for p in (
            self.state,
            self.config.parent,
            self.runs,
            self.maps,
            self.waypoints,
            self.backups,
            self.logs,
            self.records,
        ):
            require(p.resolve() == p, f"管理目录指向其他位置，已中止 {p}")
            p.mkdir(parents=True, exist_ok=True)
        if not self.config.exists():
            paths = {k: str(checked_path(v)) for k, v in bindings(original).items()}
            write(self.config, dict(format="lite3-hub/1", legacy_home=str(original), projects=paths))
        self.__init__(self.home)
        self.report()

    def report(self):
        print("工作区", self.root, "· 仅查看文件，不启动服务")
        for key in ("light", "trial", "runtime", "radar", "viewer", "nav", "review", "obstacle"):
            dest = getattr(self, key)
            print("  ", key, "→", dest, "" if dest.is_dir() else "（待接入）")
        for name, files in PROFILES.items():
            root = self.versions / name
            ok = all(
                (root / f).is_file() and hashlib.sha256((root / f).read_bytes()).hexdigest() == d
                for f, d in files.items()
            )
            print("  ", name, "运行文件已校验" if ok else "未接入或文件有变更")
        print("地图仓库", self.maps, "· 激活指针 active · 回退指针 previous")
        print("新图原始记录", self.runs, "· 导航录包", self.records)
        print("查看共用镜像用 lite3 image plan，检查已安装的环境用 lite3 image verify。")

    def env(self):
        return {
            **os.environ,
            "HOME": str(self.home),
            "L3_LIGHT": str(self.light),
            "L3_NAV": str(self.nav),
            "L3_RUNS": str(self.runs),
            "L3_RADAR": str(self.radar),
            "L3_WAYPOINTS": str(self.waypoints),
            "L3_LOGS": str(self.logs),
            "L3_TRIAL": str(self.trial),
            "L3_RUNTIME": str(self.runtime),
            "L3_VIEWER": str(self.viewer),
            "L3_REVIEW": str(self.review),
            "L3_OBSTACLE": str(self.obst),
            "L3_SLAM_IMAGE": SLAM_IMAGE,
            "L3_NAV_IMAGE": NAV_IMAGE,
            "L3_GUI_IMAGE": GUI_IMAGE,
        }

    def images(self, action):
        require(action in ("plan", "verify"), "请选择 plan 或 verify。")
        subprocess.run(
            ["bash", APP / "docker/inspect_existing.sh", "--" + action], check=True, env=self.env()
        )


def layout_of(cat):
    return getattr(cat, "layout", None)


def host_env(cat):
    layout = layout_of(cat)
    if layout:
        return layout.env()
    return {**os.environ, "HOME": str(cat.home)}
