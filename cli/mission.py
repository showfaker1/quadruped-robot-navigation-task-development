"""Run the pinned field runner in the foreground. Check and execute never share a flag."""

import os
from pathlib import Path
import re
import signal
import subprocess as sp
import sys
import time
import uuid

from contextlib import contextmanager
from catalog import read, require, write
from recorder import record
from workspace import NAV_IMAGE
from services import BRIDGE, DIAG, PROFILES, capture, check_profile, containers, occupied, source


def runner(ver, path, resume, execute=False):
    mode = "--execute-vendor-mode" if execute else "--check"
    script = Path(__file__).with_name("field.sh")
    cmd = ["bash", script, mode, path, "--approach-start"]
    if resume is not None:
        cmd += ["--resume-at", "wp_" + str(resume)]
    return cmd


def preflight(ver, run, path, resume):
    check = sp.run(
        runner(ver, path, resume),
        env=dict(
            os.environ, LITE3_NAV_RUN=str(run), L3_NAV_IMAGE=NAV_IMAGE, L3_RUNTIME=str(ver / "runtime")
        ),
        stdout=sp.PIPE,
        stderr=sp.STDOUT,
        stdin=sp.DEVNULL,
        timeout=150,
        encoding="utf8",
        errors="replace",
    )
    print(check.stdout, flush=True)
    require(check.returncode == 0 and "各段规划完成。" in check.stdout, "路线预检未通过，不执行。")
    require(
        re.search(r"运动主机状态\s*[\(\[]6\s*,", check.stdout), "未确认底盘力控站立状态 6，禁止发车。"
    )
    return check.stdout


def check(svc, name=None, resume=None, execute=False):
    cat = svc.cat
    run = cat.get()
    path, route = cat.route(name)
    count = len(route["waypoints"]) - 1
    if resume is not None:
        require(2 <= resume <= count, f"续跑目标应为 2～{count} 号点。")
    docs = containers()
    svc.idle(docs)
    ver = svc.profile(docs)
    ids = svc.stack(docs, run, ver)
    svc.displayed(docs, route)
    check_profile(ver)
    print("地图", cat.current(), "路线", path.stem, "点数", count, "版本", ver.name, flush=True)
    if not execute:
        preflight(ver, run, path, resume)
        print("预检通过，未启动速度桥。")
        return
    require(sys.stdin.isatty(), "实机任务须在交互终端由现场人员确认。")
    folder = svc.records / (time.strftime("%Y%m%d-%H%M%S-") + uuid.uuid4().hex[:8])
    folder.mkdir(parents=True)
    copy = folder / "route.json"
    write(copy, route)
    task = dict(
        session=folder.name,
        map=cat.current(),
        run=run.name,
        route=path.stem,
        resume=resume,
        version=ver.name,
        containers=ids,
    )
    write(folder / "mission.json", task)
    write(svc.task, task)
    outcome = {"success": False}
    print("本次记录", folder, flush=True)
    try:
        text = preflight(ver, run, copy, resume)
        (folder / "check.log").write_text(text, encoding="utf8")
        not_cancelled(folder)
        if resume:
            print(f"从当前位置前往 {resume} 号点，标为分段续跑。")
        else:
            print(f"将从当前位置先到 1 号点，再按顺序走至 {count} 号点并回 1。")
        answer = input(
            "请确认定位与朝向正确、路线和转身范围清空、手柄急停可用。输入 RUN 发车，其他输入取消 > "
        )
        require(answer == "RUN", "已取消。")
        not_cancelled(folder)
        with record(folder) as bag:
            require(
                cat.current() == task["map"] and cat.get() == run and read(copy) == route,
                "地图或任务快照已变化。",
            )
            check_profile(ver)
            now = containers()
            svc.displayed(now, route)
            require(
                occupied(now) == {"l3-fullbag"}
                and now["l3-fullbag"]["Id"] == bag.cid
                and svc.stack(now, run, ver) == ids,
                "预检后服务已变动，已取消。",
            )
            require(bag.healthy(), bag.reason or "录包异常。")
            not_cancelled(folder)
            supervise(folder, ver, run, copy, resume, bag)
            not_cancelled(folder)
            outcome["route_finished"] = True
        outcome["success"] = True
        print("分段续跑结束，录包校验通过。" if resume else "整圈结束，录包校验通过。")
    except BaseException as exc:
        outcome["error"] = str(exc) or type(exc).__name__
        raise
    finally:
        write(folder / "result.json", outcome)
        if not (folder / "executing").exists():
            svc.task.unlink(missing_ok=True)
        else:
            print(
                "尚未确认速度桥退出，请立即用手柄确保停车，并在另一终端 lite3 nav stop。",
                file=sys.stderr,
            )


def not_cancelled(folder):
    require(not (folder / "cancel").exists(), "已收到停止请求。")


def ours(doc, folder):
    return (doc["Config"].get("Labels") or {}).get("org.lite3.session") == folder.name


def halt(ver, folder):
    """Stop this session's bridge first. Never stop an unlabelled external task."""
    docs = containers()
    for key in sorted(docs, key=lambda name: (name != BRIDGE, name == DIAG)):
        d = docs[key]
        if not ours(d, folder):
            continue
        require(source(d, "/work") == ver / "runtime", "任务容器挂载异常，请用手柄急停。")
        try:
            capture("docker", "stop", "--time", "4" if key == BRIDGE else "8", d["Id"], timeout=14)
        except (ValueError, sp.TimeoutExpired):
            if any(doc["Id"] == d["Id"] for doc in containers().values()):
                raise


def signal_group(proc, signum):
    try:
        os.killpg(proc.pid, signum)
    except ProcessLookupError:
        pass


def supervise(folder, ver, run, path, resume, bag):
    marker = folder / "executing"
    marker.touch()
    proc = None
    try:
        not_cancelled(folder)
        proc = sp.Popen(
            runner(ver, path, resume, True),
            env=dict(
                os.environ,
                LITE3_NAV_RUN=str(run),
                L3_RUNTIME=str(ver / "runtime"),
                L3_SESSION=str(folder),
                L3_NAV_IMAGE=NAV_IMAGE,
            ),
            stdin=sp.DEVNULL,
            start_new_session=True,
        )
        next_check = time.monotonic() + 3
        while proc.poll() is None:
            not_cancelled(folder)
            if time.monotonic() >= next_check:
                require(bag.healthy(), bag.reason or "录包中断。")
                next_check = time.monotonic() + 3
            time.sleep(0.15)
        require(proc.returncode == 0, "原导航程序中途退出，请查看上方停车原因和诊断日志。")
    finally:
        if proc and proc.poll() is None:
            (folder / "cancel").touch()
            signal_group(proc, signal.SIGINT)
            try:
                halt(ver, folder)
            finally:
                try:
                    proc.wait(timeout=15)
                except sp.TimeoutExpired:
                    signal_group(proc, signal.SIGTERM)
                    proc.wait(timeout=5)
        if any(ours(d, folder) for d in containers().values()):
            halt(ver, folder)
        docs = containers()
        require(
            BRIDGE not in docs and not any(ours(d, folder) for d in docs.values()),
            "仍检测到速度桥或任务容器，请立即使用手柄急停。",
        )
        marker.unlink(missing_ok=True)


def stop(svc):
    if not svc.task.is_file():
        require(
            not occupied(containers()),
            "存在不属于当前工具的任务，无法确认已停，请使用手柄停止并检查原终端。",
        )
        print("没有本工具管理的导航任务。")
        return
    task = read(svc.task)
    require(task["version"] in PROFILES, "任务版本异常，请用手柄急停。")
    key = task["session"]
    require(re.fullmatch(r"\d{8}-\d{6}-[a-f0-9]{8}", key), "任务目录记录无效。")
    folder = svc.records / key
    require(read(folder / "mission.json") == task, "任务记录不一致，请用手柄急停。")
    (folder / "cancel").touch()
    if (folder / "executing").exists():
        halt(svc.versions / task["version"], folder)
        until = time.monotonic() + 8
        while (folder / "executing").exists() and time.monotonic() < until:
            time.sleep(0.2)
        if (folder / "executing").exists():
            halt(svc.versions / task["version"], folder)
    # If the controlling terminal disappeared, clear only an idle session, under lock.
    try:
        with exclusive(svc.cat):
            if svc.task.exists() and read(svc.task) == task:
                require(not occupied(containers()), "仍有运行资源，请先核对状态，未清除任务记录。")
                svc.task.unlink()
    except BlockingIOError:
        require(not (folder / "executing").exists(), "任务仍在退出，未确认停车，立即用手柄核实。")
    require(BRIDGE not in containers(), "速度桥仍在运行，请用手柄急停。")
    print("已请求停止，未检测到速度桥。请核对现场停稳，等待原终端录包收尾。")


@contextmanager
def exclusive(cat):
    import fcntl

    cat.state.mkdir(parents=True, exist_ok=True)
    with (cat.state / "operation.lock").open("a") as file:
        fcntl.flock(file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield
