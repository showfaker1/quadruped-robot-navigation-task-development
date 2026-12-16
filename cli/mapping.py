"""Own one G2P5 mapping session. The caller holds the CLI state lock."""

import json
import math
import os
from pathlib import Path
import re
import subprocess
import uuid

from catalog import label, read, require, write

LIVE = "wlr722-lightning-live"
from workspace import TRIAL, SLAM_IMAGE as IMAGE, LAUNCH, host_env, layout_of

SCRIPT = LAUNCH / "mapping.sh"
CID = re.compile(r"[0-9a-f]{64}")


def _docker(*args, timeout=15):
    try:
        result = subprocess.run(
            ["docker", *args], text=True, capture_output=True, timeout=timeout, check=False
        )
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError(f"Docker {args[0]} 超时，请复核建图容器状态后重试") from exc
    if result.returncode:
        raise RuntimeError(f"Docker {args[0]} 执行失败，{result.stderr.strip()}")
    return result.stdout


def _present(cid):
    # A failed daemon query must never be interpreted as a stopped mapper.
    lines = _docker("ps", "--all", "--no-trunc", "--format", "{{.ID}} {{.Names}}")
    for line in lines.splitlines():
        parts = line.split()
        require(len(parts) == 2 and CID.fullmatch(parts[0]), "无法确认容器列表")
        if parts[0] == cid or parts[1] == LIVE:
            require(
                parts == [cid, LIVE], "建图容器名称或 ID 已改变，拒绝接管或停止，请核对 docker ps -a"
            )
            return True
    return False


def _check_live(cat, cid, run):
    data = json.loads(_docker("inspect", "--type", "container", cid))
    require(
        isinstance(data, list) and len(data) == 1 and isinstance(data[0], dict), "无法确认唯一的建图容器"
    )
    obj = data[0]
    config = obj.get("Config") or {}
    labels = config.get("Labels") or {}
    require(
        obj.get("Id") == cid
        and obj.get("Name") == "/" + LIVE
        and config.get("Image") == IMAGE
        and labels.get("org.lite3.lightning.mode") == "fine_g2p5trial"
        and labels.get("org.lite3.lightning.run") == str(run),
        "容器身份、镜像或 G2P5 运行标签不匹配",
    )
    for destination, source, writable in (
        ("/run-data", run, True),
        (
            "/lightning",
            (layout_of(cat).trial if layout_of(cat) else cat.light / TRIAL) / "integration_clone",
            False,
        ),
        ("/lightning/live", cat.light / "live", False),
    ):
        mounts = [m for m in obj.get("Mounts", []) if m.get("Destination") == destination]
        require(
            len(mounts) == 1
            and mounts[0].get("Type") == "bind"
            and mounts[0].get("Source") == str(source)
            and mounts[0].get("RW") is writable,
            f"建图容器挂载不一致 {destination}",
        )
    status = (obj.get("State") or {}).get("Status")
    require(status in ("running", "exited"), f"容器状态 {status} 暂不允许操作，请稍后重试")
    return status


def _pending(cat):
    require(not cat.pending.is_symlink() and cat.pending.is_file(), "没有本工具启动的待保存建图")
    session = read(cat.pending)
    require(
        isinstance(session, dict)
        and {"cid", "tag"} <= session.keys()
        and type(session.get("no_activate")) is bool,
        "建图记录损坏",
    )
    label(session.get("name"))
    cid = session.get("cid")
    require(cid is None or (isinstance(cid, str) and CID.fullmatch(cid)), "建图记录 ID 无效")
    return session


def _identify(cat, session):
    # The launcher writes a full CID and the new run path. Retain its output so
    # an interrupted CLI can recover these on stop without guessing the latest run.
    trace = session.get("trace")
    require(
        isinstance(trace, str) and re.fullmatch(r"mapping-[a-f0-9]{32}\.log", trace),
        "无效的建图启动日志名称",
    )
    path = cat.state / trace
    require(path.is_file() and not path.is_symlink(), "建图启动日志缺失")
    lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    ids = [line for line in lines if CID.fullmatch(line)]
    paths = [
        Path(line.removeprefix("本次日志和地图目录 "))
        for line in lines
        if line.startswith("本次日志和地图目录 ")
    ]
    require(
        len(ids) == len(paths) == 1 and paths[0] == cat.run(paths[0].name),
        f"无法确认本轮建图 ID 和目录。请核对 {path}，容器已退出时可用 lite3 stop_mapping --abandon",
    )
    session.update(cid=ids[0], tag=paths[0].name)
    write(cat.pending, session)


def _viewer(cat, run):
    script = LAUNCH / "mapping_view.sh"
    if not os.environ.get("DISPLAY"):
        print(f"当前无 X11 显示，建图仍在运行。可在有显示的终端执行 lite3 mapping_view")
        return
    try:
        # RViz can be reopened after a window closes or X11 fails during the same run.
        log = run / f"mapping-rviz-{uuid.uuid4().hex}.log"
        with log.open("xb") as output:
            subprocess.Popen(
                ["bash", str(script)],
                env=host_env(cat),
                stdin=subprocess.DEVNULL,
                stdout=output,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        print(f"已请求打开 RViz，窗口未出现时检查 {log}")
    except OSError as exc:
        print(f"建图已启动，打开 RViz 失败 {exc}")


def start(cat, name: str, silent: bool, no_activate: bool, height: float = 0.497):
    folder = cat.folder(name)
    require(
        not cat.pending.exists() and not cat.pending.is_symlink(),
        "有待保存的建图，请先执行 lite3 stop_mapping",
    )
    require(not folder.exists() and not folder.is_symlink(), f"地图 {name} 已存在，请换名称")
    require(
        type(height) in (int, float) and math.isfinite(height) and height > 0,
        "雷达安装高度须为正数，单位米",
    )
    source = "user_measured_497mm_standing" if height == 0.497 else f"cli_{height}m_standing"
    script = SCRIPT
    require(script.is_file() and not script.is_symlink(), f"未找到 G2P5 启动脚本 {script}")
    require(not cat.runs.is_symlink(), "建图 runs 目录不得为软链接")
    session = dict(
        name=name, no_activate=no_activate, cid=None, tag=None, trace=f"mapping-{uuid.uuid4().hex}.log"
    )
    write(cat.pending, session)
    log = cat.state / session["trace"]
    with log.open("xb") as output:
        result = subprocess.run(
            [
                "bash",
                str(script),
                "--lidar-height",
                str(height),
                "--height-source",
                source,
                "--min-height",
                "0.10",
                "--max-height",
                "1.20",
            ],
            env=host_env(cat),
            stdout=output,
            stderr=subprocess.STDOUT,
            check=False,
        )
    if result.returncode:
        try:
            if not _present(None):
                cat.pending.unlink()
        except (ValueError, OSError, RuntimeError) as exc:
            raise RuntimeError(f"G2P5 启动结果待核查，保留建图记录，请检查 {log}。{exc}") from exc
        details = log.read_text(encoding="utf-8", errors="replace")[-700:]
        raise RuntimeError(f"G2P5 启动失败，检查 {log}\n{details}")
    _identify(cat, session)
    run = cat.run(session["tag"])
    require(
        _check_live(cat, session["cid"], run) == "running", f"建图容器已退出，请检查 {run}/launcher.log"
    )
    print(
        f"已启动建图容器，地图名 {name}。保持静止，等待 IMU 初始化并确认地图在更新。\n"
        f"运行目录 {run}\n结束并保存请执行 lite3 stop_mapping"
    )
    if not silent:
        _viewer(cat, run)
    return run


def stop(cat):
    session = _pending(cat)
    if session["cid"] is None:
        _identify(cat, session)
    run = cat.run(session.get("tag"))
    cid = session["cid"]
    if _present(cid) and _check_live(cat, cid, run) == "running":
        # Same TERM / 45 s grace period as start_g2p5_trial.sh --stop, but
        # address the inspected immutable ID instead of reusing a mutable name.
        _docker("stop", "--time", "45", cid, timeout=60)
        if _present(cid):
            require(_check_live(cat, cid, run) == "exited", "建图尚未退出，请稍后重试保存")
    name = session["name"]
    activate = not session["no_activate"]
    try:
        if cat.folder(name).exists():
            # A previous attempt may have committed the map before switching failed.
            require(cat.matches(name, run), f"地图名 {name} 已指向另一轮建图")
            if activate:
                cat.switch(name)
        else:
            # Catalog hashes all required files before publishing the entry.
            cat.register(name, run, activate=activate)
    except (ValueError, OSError, RuntimeError) as exc:
        raise RuntimeError(
            f"地图尚未完成登记，已保留原件及待保存记录。检查 {run}/lightning.log。"
            f"可重试 lite3 stop_mapping，放弃登记用 lite3 stop_mapping --abandon。\n{exc}"
        ) from exc
    cat.pending.unlink()
    print(f"地图 {name} 已保存，" + ("已选为当前地图。" if activate else "当前地图未切换。"))
    return run


def abandon(cat):
    session = _pending(cat)
    cid = session["cid"]
    if _present(cid):
        run = cat.run(session.get("tag"))
        require(_check_live(cat, cid, run) == "exited", "建图容器仍在运行，不能解除记录")
    cat.pending.unlink()
    print(f"仅解除了 {session['name']} 的待保存记录。原始目录和日志均保留。")
