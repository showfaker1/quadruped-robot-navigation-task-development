"""Host adapters. A container name by itself is never evidence of which map it uses."""

import hashlib
import json
import os
from pathlib import Path
import subprocess as sp
import time
import uuid
from workspace import (
    FIXED,
    DYNAMIC,
    PROFILES,
    navigation_profile,
    NAV_IMAGE,
    SLAM_IMAGE,
    GUI_IMAGE,
    LAUNCH,
    layout_of,
    host_env,
    legacy,
)

from catalog import grid, label, read, require, write

MAPPING = "wlr722-lightning-live"
LOC = "wlr722-localization-check"
REVIEW = "wlr722-motion-review"
OBST = "lite3-nav-obstacles"
NAV = "wlr722-nav2-runtime"
BRIDGE = "lite3-nav-velocity"
DIAG = "lite3-nav-diagnostics"

BUSY = {BRIDGE, DIAG, "l3-fullbag", "lite3-nav-route", "lite3-nav-runner", "lite3-nav-fullbag"}
STACK = (LOC, REVIEW, OBST, NAV)


def capture(*args, timeout=8, env=None):
    result = sp.run(
        list(args),
        env=env,
        encoding="utf-8",
        errors="replace",
        stdout=sp.PIPE,
        stderr=sp.PIPE,
        timeout=timeout,
        stdin=sp.DEVNULL,
    )
    require(not result.returncode, (result.stderr or result.stdout or str(args[0]))[-600:].strip())
    return result.stdout.strip()


def containers():
    # An unrelated --rm container can disappear between ps and inspect.
    for attempt in range(3):
        ids = capture("docker", "ps", "-aq", "--no-trunc").split()
        if not ids:
            return {}
        try:
            docs = json.loads(capture("docker", "inspect", "--type", "container", *ids))
            return {doc["Name"].lstrip("/"): doc for doc in docs}
        except ValueError:
            if attempt == 2:
                raise
            time.sleep(0.08)


def source(doc, target):
    for mount in doc.get("Mounts", ()):
        if mount["Destination"] == target and mount["Type"] == "bind" and not mount["RW"]:
            return Path(mount["Source"])
    return None


def running(doc):
    return bool(
        doc
        and doc["State"]["Running"]
        and not doc["State"].get("Paused")
        and not doc["State"].get("Restarting")
    )


def occupied(docs):
    busy = set()
    for key, doc in docs.items():
        # Old recorders leave exited containers behind. Keep unknown, paused,
        # restarting and active states blocking, and reserve our own names.
        state = doc.get("State", {})
        if (
            key == "lite3-nav-fullbag"
            and state.get("Status") == "exited"
            and state.get("Running") is False
        ):
            continue
        if (
            key in BUSY
            or source(doc, "/route.json")
            or "/work/run_loop.py" in " ".join(doc["Config"].get("Cmd") or [])
        ):
            busy.add(key)
    return busy


def viewer(doc):
    return source(doc, "/saved") and source(doc, "/waypoints.rviz")


def check_profile(root):
    require(root.name in PROFILES and root.resolve() == root, f"未知导航版本或重定向 {root}")
    expected = PROFILES[root.name]
    for path, digest in expected.items():
        file = root / path
        require(
            file.is_file()
            and file.resolve() == file
            and hashlib.sha256(file.read_bytes()).hexdigest() == digest,
            f"缺少导航版本文件或校验不符 {file}",
        )
    for file in (root / "runtime").iterdir():
        require(
            "runtime/" + file.name in expected or file.name == "__pycache__",
            f"导航程序目录有未核对的文件 {file}",
        )
    return len(expected)


def nav_command(ver, run):
    cmd = [
        "docker",
        "run",
        "--detach",
        "--rm",
        "--init",
        "--pull=never",
        "--name",
        NAV,
        "--network",
        "host",
        "--ipc",
        "host",
        "--user",
        f"{os.getuid()}:{os.getgid()}",
        "--read-only",
        "--tmpfs",
        "/tmp",
    ]
    for var in (
        "HOME=/tmp",
        "ROS_LOG_DIR=/tmp/ros",
        "ROS_DOMAIN_ID=191",
        "ROS_LOCALHOST_ONLY=1",
        "RCUTILS_LOGGING_BUFFERED_STREAM=0",
        "LITE3_NAV_MODE=live",
    ):
        cmd += ["-e", var]
    mounts = {"/maps": grid(run), "/nav_runtime": ver / "runtime"}
    launch = "/nav_runtime/nav2_runtime.launch.py"
    if ver.name == DYNAMIC:
        launch = "/dynamic.launch.py"
        mounts[launch] = ver / "dynamic.launch.py"
    for dst, src in mounts.items():
        cmd += ["--mount", f"type=bind,src={src},dst={dst},readonly"]
    return cmd + [
        "--entrypoint",
        "/bin/bash",
        NAV_IMAGE,
        "-ec",
        "source /opt/ros/humble/setup.bash\nexec ros2 launch " + launch,
    ]


class Services:
    def __init__(self, cat):
        self.cat = cat
        self.layout = w = layout_of(cat)
        self.versions = w.versions if w else cat.nav / "candidates"
        self.review = w.review if w else legacy(cat.home)["review"]
        self.obst = w.obst if w else legacy(cat.home)["obstacle"]
        self.records = w.records if w else cat.state / "records"
        self.waypoints = w.waypoints if w else cat.nav / "waypoints"
        self.owner = cat.state / "services.json"
        self.task = cat.state / "task.json"

    def idle(self, docs, switching=False):
        require(not self.task.exists(), "有任务记录，先执行 lite3 nav stop 确认收尾。")
        require(not self.cat.pending.exists(), "存在建图记录，请先执行 lite3 stop_mapping。")
        busy = occupied(docs) | {MAPPING}.intersection(docs)
        if switching:
            busy |= set(STACK).intersection(docs)
            busy.update(k for k, d in docs.items() if viewer(d))
        require(
            not busy,
            "仍占用资源 "
            + ", ".join(sorted(busy))
            + "。请先停止任务、关闭地图窗口，必要时执行 lite3 down。",
        )

    def idle_for_save(self, docs):
        require(
            not self.task.exists()
            and not occupied(docs)
            and not set(STACK).intersection(docs)
            and not any(viewer(d) for d in docs.values()),
            "请先关闭旧地图窗口和导航服务，再保存建图。",
        )

    def displayed(self, docs, route):
        for doc in docs.values():
            if not running(doc) or not viewer(doc):
                continue
            path = source(doc, "/shown_route.json")
            require(path and path.is_file(), "RViz 没有显示所选路线，请关闭窗口后 lite3 map view。")
            shown = read(path)
            require(
                shown.get("map_sha256") == route["map_sha256"]
                and shown.get("waypoints") == route["waypoints"][:-1],
                "RViz 显示的路线和预检路线不同，请 lite3 route use 选择后关窗并 lite3 map view。",
            )

    def verify(self, key, doc, run, ver=None):
        require(running(doc), f"{key} 未运行或处于暂停状态。")
        cfg = doc["Config"]
        image = SLAM_IMAGE if key in (LOC, REVIEW) else NAV_IMAGE
        require(cfg["Image"] == image, f"{key} 未使用板卡已核验的镜像 {image}。请先核对原服务。")
        env = set(cfg.get("Env", []))
        require({"ROS_DOMAIN_ID=191", "ROS_LOCALHOST_ONLY=1"} <= env, f"{key} ROS 域或本机隔离不一致。")
        if key == LOC:
            ok = source(doc, "/map") == grid(run) and source(doc, "/lightning") == self.cat.light
        elif key == REVIEW:
            ok = source(doc, "/review") == self.review and "USE_VALIDATED_MAP_POSE=true" in env
        elif key == OBST:
            ok = (
                source(doc, "/work/obstacle_cloud_cpp") == self.obst / "build/obstacle_cloud_cpp"
                and (cfg.get("Cmd") or [""])[-1] == "true"
            )
        else:
            require(key == NAV and ver is not None, "缺少 Nav2 版本")
            launch = (
                "/dynamic.launch.py" if ver.name == DYNAMIC else "/nav_runtime/nav2_runtime.launch.py"
            )
            ok = (
                cfg["Image"] == NAV_IMAGE
                and source(doc, "/maps") == grid(run)
                and source(doc, "/nav_runtime") == ver / "runtime"
                and "LITE3_NAV_MODE=live" in env
                and "ros2 launch " + launch in " ".join(cfg.get("Cmd") or [])
                and (ver.name != DYNAMIC or source(doc, launch) == ver / "dynamic.launch.py")
            )
        require(ok, f"{key} 的地图、启动选项或版本不匹配，拒绝复用。先核对 lite3 status。")

    def matching(self, docs, run):
        for key, doc in docs.items():
            if viewer(doc):
                require(source(doc, "/saved") == run, f"{key} 正显示其他地图，请先关闭该 RViz。")
        if LOC in docs:
            self.verify(LOC, docs[LOC], run)
        if NAV in docs:
            require(source(docs[NAV], "/maps") == grid(run), "Nav2 仍挂着其他地图。")

    def profile(self, docs):
        mounted = source(docs.get(NAV, {}), "/nav_runtime")
        require(
            mounted
            and mounted.name == "runtime"
            and mounted.parent.name in PROFILES
            and mounted.parent.parent == self.versions,
            "请先 lite3 nav start。未发现受支持的 Nav2 挂载。",
        )
        return mounted.parent

    def stack(self, docs, run, ver):
        self.matching(docs, run)
        for key in STACK:
            self.verify(key, docs.get(key), run, ver)
        return {key: docs[key]["Id"] for key in STACK}

    def remember(self, key, doc):
        owned = read(self.owner) if self.owner.exists() else {}
        owned[key] = doc["Id"]
        write(self.owner, owned)

    def ensure(self, key, cmd, run, ver=None):
        current = containers().get(key)
        if current:
            self.verify(key, current, run, ver)
            return
        out = capture(*cmd, timeout=30, env=host_env(self.cat))
        doc = containers().get(key)
        self.verify(key, doc, run, ver)
        require(doc["Id"] in out, f"{key} 启动回执与容器 ID 不一致。")
        self.remember(key, doc)
        if key == NAV:
            time.sleep(5)

    def background(self, cmd, name):
        logs = self.layout.logs if self.layout else self.cat.state / "logs"
        logs.mkdir(parents=True, exist_ok=True)
        path = logs / (name + "-" + uuid.uuid4().hex[:10] + ".log")
        print("日志", path, flush=True)
        with path.open("xb") as fp:
            proc = sp.Popen(
                cmd,
                env=host_env(self.cat),
                stdout=fp,
                stderr=sp.STDOUT,
                stdin=sp.DEVNULL,
                start_new_session=True,
            )
        return proc, path

    def wait(self, key, proc, log, run, timeout=30):
        until = time.monotonic() + timeout
        while time.monotonic() < until and proc.poll() is None:
            docs = containers()
            for name, doc in docs.items():
                if key == LOC and name == LOC and running(doc):
                    self.verify(key, doc, run)
                    self.remember(key, doc)
                    return
                if key == "viewer" and running(doc) and viewer(doc) and source(doc, "/saved") == run:
                    self.remember(name, doc)
                    return
            time.sleep(0.4)
        raise RuntimeError(
            f"尚未确认 {key} 就绪，请先查 lite3 status 和 {log}\n"
            + log.read_text(encoding="utf8", errors="replace")[-500:]
        )

    def localization(self, silent=False):
        run = self.cat.get()
        docs = containers()
        self.idle(docs)
        self.matching(docs, run)
        if not silent:
            require(os.getenv("DISPLAY"), "RViz 需要 X11 转发。无界面定位请用 lite3 localization -s。")
        if LOC not in docs:
            require(NAV not in docs, "旧 Nav2 仍在运行，先执行 lite3 down。")
            cmd = ["bash", LAUNCH / "localization.sh", "--nav", run]
            self.wait(LOC, *self.background(cmd, "localization"), run)
        # robot_body_markers.py in RViz consumes /nav_readonly/markers from this observer.
        self.ensure(REVIEW, ["bash", LAUNCH / "review.sh", "--matched"], run)
        print(
            "定位容器已运行，地图", self.cat.current(), "。请站稳后用 2D Pose Estimate 对齐位置和狗头。"
        )
        if not silent:
            self.view(run)

    def view(self, run):
        docs = containers()
        self.idle(docs)
        self.matching(docs, run)
        if any(viewer(doc) and running(doc) for doc in docs.values()):
            print("该地图窗口已打开。若更换了路线，请关闭窗口并重新执行 lite3 map view。")
            return
        require(os.getenv("DISPLAY"), "需要 X11 转发才能打开 RViz。")
        cmd = ["bash", LAUNCH / "waypoints.sh"]
        if self.cat.routes():
            route, record = self.cat.route()
            record["waypoints"].pop()
            display = self.cat.state / "display" / (uuid.uuid4().hex + ".json")
            write(display, record)
            cmd += ["--show-route", run, display]
            print("显示路线", route.stem)
        else:
            cmd.append(run)
        self.wait("viewer", *self.background(cmd, "viewer"), run)

    def points(self, name):
        cat = self.cat
        run = cat.get()
        docs = containers()
        self.idle(docs)
        self.matching(docs, run)
        require(label(name) not in cat.routes(), "已有同名路线，请另取名称。")
        require(not any(viewer(d) for d in docs.values()), "先关闭普通地图窗口，打点会打开专用 RViz。")
        folder = self.waypoints / run.name
        old = set(folder.glob("route_*.json"))
        print(
            "用 Publish Point 按顺序打点，至少两点，末尾不用重复起点。关闭 RViz 完成导入。", flush=True
        )
        sp.run(["bash", LAUNCH / "waypoints.sh", "--record", run], check=True, env=host_env(cat))
        new = set(folder.glob("route_*.json")) - old
        require(len(new) == 1, f"无法唯一确定打点文件，请用 lite3 route add 导入 {folder} 下的记录。")
        print("已封环，点数", cat.add_route(name, read(new.pop())))

    def prepare(self, dynamic=False, obstacles_only=False):
        run = self.cat.get()
        docs = containers()
        self.idle(docs)
        self.matching(docs, run)
        require(LOC in docs, "请先 lite3 localization 并在 RViz 对齐。")
        ver = self.versions / navigation_profile(dynamic)
        starts = {
            REVIEW: ["bash", LAUNCH / "review.sh", "--matched"],
            OBST: ["bash", LAUNCH / "obstacle.sh", "--front-180"],
        }
        if not obstacles_only:
            check_profile(ver)
            starts[NAV] = nav_command(ver, run)
        for key in starts:
            if key in docs:
                self.verify(key, docs[key], run, ver)
        for key, cmd in starts.items():
            self.ensure(key, cmd, run, ver)
        if not obstacles_only:
            self.stack(containers(), run, ver)
            print("导航环境", ver.name, "，全局动态重规划" + ("已选用实验版" if dynamic else "未启用"))
        print(
            "前向 180° 局部避障容器已核对。未启动速度桥。下一步",
            "lite3 nav start" if obstacles_only else "lite3 nav check",
        )

    def down(self):
        docs = containers()
        require(not occupied(docs) and not self.task.exists(), "请先 lite3 nav stop 并等待任务退出。")
        owned = read(self.owner) if self.owner.exists() else {}
        for key in [NAV, OBST, REVIEW, *[k for k in owned if k not in STACK], LOC]:
            if key not in docs:
                continue
            if key not in owned or docs[key]["Id"] != owned[key]:
                print("保留外部容器", key)
                continue
            capture("docker", "stop", "--time", "12", owned[key], timeout=22)
            print("已停止", key)
        self.owner.unlink(missing_ok=True)
