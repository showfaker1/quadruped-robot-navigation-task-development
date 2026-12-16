"""ROS 2 Humble full-run recording. No movement, navigation or map commands."""

from collections import Counter
from contextlib import closing, contextmanager
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import sqlite3
import subprocess
from time import monotonic, sleep

NAME = "l3-fullbag"
from workspace import NAV_IMAGE as IMAGE

VOLUME = 500_000_000
CACHE = 33_554_432
TOPICS = (
    "/lite3_nav/limited_cmd",
    "/lite3_nav/controller_cmd",
    "/lite3_nav/velocity_armed",
    "/lite3_nav/plan",
    "/lite3_nav/lookahead_point",
    "/lite3_nav/lookahead_collision_arc",
    "/lite3_nav/received_global_plan",
    "/lite3_nav/obstacle_cloud",
    "/lite3_nav/local_costmap/costmap_raw",
    "/lite3_nav/local_costmap/published_footprint",
    "/nav_readonly/leg_odom",
    "/nav_readonly/body_status",
    "/nav_readonly/map_anchor",
    "/lightning/map_localization",
    "/lightning/map_localization_scan",
    "/lightning/odom",
    "/vanjee_lidar_imu_packets",
    "/tf",
    "/tf_static",
    "/rosout",
    "/lite3_nav/global_costmap/costmap_raw",
    "/lite3_nav/global_obstacles",
)
# Some topics appear only after the route starts or only with dynamic planning.
REQUIRED = frozenset(
    {
        "/nav_readonly/leg_odom",
        "/nav_readonly/body_status",
        "/nav_readonly/map_anchor",
        "/tf",
        "/lite3_nav/obstacle_cloud",
        "/lightning/map_localization",
        "/lightning/map_localization_scan",
        "/vanjee_lidar_imu_packets",
    }
)


def _docker(*args, timeout=5):
    try:
        result = subprocess.run(
            ["docker", *args],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            encoding="utf-8",
            errors="replace",
            timeout=timeout,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise RuntimeError(f"录包容器 {args[0]} 失败，{exc}") from exc
    if result.returncode:
        raise RuntimeError(f"录包容器 {args[0]} 失败，{result.stdout.strip()[-500:]}")
    return result.stdout.strip()


def _user():
    if not hasattr(os, "getuid") or os.getuid() == 0:
        raise RuntimeError("请用 Jetson 普通用户执行录包，容器沿用其 UID 和 GID")
    return f"{os.getuid()}:{os.getgid()}"


def _create(folder):
    uid = _user()
    if "," in str(folder) or any(c in str(folder) for c in ('"', "\r", "\n")):
        raise RuntimeError("录包路径不能包含逗号、双引号或换行")
    if _docker("ps", "-aq", "--filter", f"name=^/{NAME}$"):
        raise RuntimeError(f"{NAME} 已存在，请先核对上一轮录包")
    if shutil.disk_usage(folder).free < VOLUME + CACHE:
        raise RuntimeError("剩余空间不足以保存一个录包分卷和缓存")
    # Reserve the name first, so the exact ID is known before starting the process.
    output = _docker(
        "create",
        "--name",
        NAME,
        "--init",
        "--pull=never",
        "--stop-signal",
        "SIGINT",
        "--network",
        "host",
        "--ipc",
        "host",
        "--read-only",
        "--tmpfs",
        "/tmp",
        "--user",
        uid,
        "-e",
        "HOME=/tmp",
        "-e",
        "ROS_LOG_DIR=/tmp/ros",
        "-e",
        "ROS_DOMAIN_ID=191",
        "-e",
        "ROS_LOCALHOST_ONLY=1",
        "--mount",
        f"type=bind,src={folder},dst=/data",
        "--entrypoint",
        "/bin/bash",
        IMAGE,
        "-ec",
        'source /opt/ros/humble/setup.bash; exec ros2 bag record "$@"',
        "l3-recorder",
        "--node-name",
        "l3_full_recorder",
        "--storage",
        "sqlite3",
        "--max-cache-size",
        str(CACHE),
        "-b",
        str(VOLUME),
        "-o",
        "/data/bag",
        *TOPICS,
        timeout=12,
    )
    cid = output.splitlines()[-1] if output else ""
    if not re.fullmatch("[0-9a-f]{64}", cid):
        raise RuntimeError("录包容器未返回完整 ID，未启动")
    return cid


def _digest(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for part in iter(lambda: stream.read(2**20), b""):
            h.update(part)
    return h.hexdigest()


def _verify(folder):
    """Only called after Docker confirms exit, never open a live database."""
    bag = folder / "bag"
    meta = bag / "metadata.yaml"
    volumes = sorted(bag.glob("bag_*.db3"))
    if not volumes or not meta.is_file() or meta.is_symlink():
        raise RuntimeError("录包缺少 SQLite 分卷或 metadata.yaml")
    # Humble's top-level message_count is the least indented message_count.
    counts = re.findall(r"^( *)message_count: *(\d+) *$", meta.read_text(encoding="utf-8"), re.M)
    if not counts:
        raise RuntimeError("录包元数据缺少消息总数")
    expected = int(min(counts, key=lambda item: len(item[0]))[1])
    topics = Counter()
    for path in volumes:
        if path.is_symlink() or not path.is_file() or not path.stat().st_size:
            raise RuntimeError(f"录包分卷无效 {path.name}")
        with closing(sqlite3.connect(path.as_uri() + "?mode=ro&immutable=1", uri=True)) as db:
            if db.execute("PRAGMA quick_check").fetchall() != [("ok",)]:
                raise RuntimeError(f"录包分卷校验失败 {path.name}")
            for name, n in db.execute(
                "SELECT t.name, count(*) FROM messages m JOIN topics t ON t.id=m.topic_id "
                "GROUP BY t.name"
            ):
                topics[name] += n
    actual = sum(topics.values())
    if actual != expected or not actual:
        raise RuntimeError(f"实际消息数 {actual} 与元数据 {expected} 不匹配或为空")
    missing = REQUIRED.difference(topics)
    if missing:
        raise RuntimeError(f"录包缺少必要消息 {', '.join(sorted(missing))}")
    sums = "".join(f"{_digest(f)}  bag/{f.name}\n" for f in [*volumes, meta])
    (folder / "bag.sha256").write_text(sums, encoding="utf-8")
    return {"volumes": len(volumes), "messages": actual, "topics": dict(topics)}


class _Recording:
    def __init__(self, folder, cid):
        self.folder, self.cid = folder, cid
        self.size = 0
        self.last_growth = monotonic()
        self.reason = ""

    def _state(self):
        info = _docker(
            "inspect",
            "--type",
            "container",
            "--format",
            "{{.Id}} {{.Name}} {{.State.Status}} {{.State.ExitCode}}",
            self.cid,
            timeout=3,
        ).split()
        if len(info) != 4 or info[0] != self.cid:
            raise RuntimeError("录包容器 ID 与启动记录不一致")
        return info[1:]

    def _sample(self):
        name, state, _ = self._state()
        if name != "/" + NAME or state != "running":
            raise RuntimeError(f"录包容器名称或状态异常 {name} {state}")
        if shutil.disk_usage(self.folder).free < CACHE * 2:
            raise RuntimeError("录包磁盘空间不足，需预留写入与收尾缓存")
        # stat only. Include every split so rollover does not mask stalled writes.
        size = sum(f.stat().st_size for f in (self.folder / "bag").glob("bag_*.db3"))
        if size < self.size:
            raise RuntimeError("录包分卷丢失或缩小")
        if size > self.size:
            self.size, self.last_growth = size, monotonic()

    def wait_ready(self):
        deadline = monotonic() + 20
        baseline = None
        missing = REQUIRED
        while monotonic() < deadline:
            self._sample()
            logs = _docker("logs", self.cid, timeout=3)
            subscribed = set(re.findall(r"""Subscribed to topic ['"]([^'"]+)['"]""", logs))
            missing = REQUIRED - subscribed
            if not missing and self.size > 0:
                if baseline is not None and self.size > baseline:
                    return
                baseline = self.size
            sleep(0.5)
        reason = "未订阅 " + ", ".join(sorted(missing)) if missing else "分卷未持续增长"
        raise RuntimeError(f"录包启动未通过，{reason}")

    def healthy(self):
        if self.reason:
            return False
        try:
            self._sample()
            if monotonic() - self.last_growth > 8:
                self.reason = "录包分卷超过 8 秒未增长"
        except (RuntimeError, OSError) as exc:
            self.reason = str(exc)
        return not self.reason

    def finish(self):
        evidence = {"id": self.cid, "verified": False, "health_error": self.reason}
        try:
            _, state, _ = self._state()
            if state == "running":
                # --stop-signal SIGINT is set at create time. Never stop by name.
                _docker("stop", "--timeout", "25", self.cid, timeout=32)
            _, end, code = self._state()
            evidence.update(status=end, exit_code=code)
            if end not in ("exited", "created"):
                raise RuntimeError(f"无法确认录包已退出，保留容器 {self.cid}")
            logs = _docker("logs", self.cid, timeout=10) if end == "exited" else ""
            (self.folder / "recorder.log").write_text(logs + "\n", encoding="utf-8")
            _docker("rm", self.cid)
            if end == "created":
                return
            if state != "running" or code != "0":
                raise RuntimeError(f"录包意外退出，状态 {state}，退出码 {code}")
            evidence.update(_verify(self.folder))
            evidence["verified"] = True
        except (RuntimeError, OSError, sqlite3.Error, ValueError) as exc:
            evidence["error"] = str(exc)
            raise RuntimeError(f"录包收尾失败，{exc}") from exc
        finally:
            (self.folder / "recording.json").write_text(
                json.dumps(evidence, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
            )


@contextmanager
def record(folder: Path):
    """Yield after confirmed subscriptions and growth. The caller supervises motion."""
    try:
        folder = Path(folder).resolve()
        folder.mkdir(parents=True, exist_ok=True)
        for name in ("bag", "recorder.log", "recording.json", "bag.sha256"):
            if os.path.lexists(folder / name):
                raise RuntimeError(f"录包路径已存在，保留原数据 {folder / name}")
        session = _Recording(folder, _create(folder))
    except OSError as exc:
        raise RuntimeError(f"录包目录准备失败，{exc}") from exc
    try:
        try:
            _docker("start", session.cid, timeout=12)
            session.wait_ready()
        except (RuntimeError, OSError) as exc:
            session.reason = str(exc)
            raise RuntimeError(f"无法确认录包就绪，{exc}") from exc
        yield session
    finally:
        try:
            session.finish()
        except (OSError, RuntimeError) as exc:
            prefix = f"{session.reason}。" if session.reason else ""
            raise RuntimeError(f"{prefix}无法确认录包完整，{exc}") from exc
