"""Lite3 · acrylic host operator commands. No hardware activity on import."""

import argparse
import os
from pathlib import Path
import signal
import subprocess as sp
import sys
import time

from catalog import Catalog, TAG, label, read, require, write
from workspace import Workspace, LAUNCH, host_env, navigation_profile
import mapping
import mission
import portable
from services import (
    Services,
    LOC,
    REVIEW,
    OBST,
    NAV,
    BRIDGE,
    MAPPING,
    FIXED,
    check_profile,
    containers,
    running,
    source,
)


def parser():
    p = argparse.ArgumentParser(
        prog="lite3",
        description="Lite3 亚克力板 · 地图、定位与巡检",
        epilog="首次 lite3 setup → lite3 image verify → lite3 init。日常 lite3 localization → lite3 nav start → lite3 nav check → lite3 nav run patrol01。",
    )
    commands = p.add_subparsers(dest="verb", metavar="命令")

    def cmd(name, help_text, group=commands):
        return group.add_parser(name, help=help_text, description=help_text)

    def group(name, desc):
        return cmd(name, desc).add_subparsers(dest="action", metavar="操作", required=True)

    setup = cmd("setup", "建立宿主机项目工作区，接入已有代码，不启动容器")
    setup.add_argument("--from", dest="source", type=Path, help="原项目所在的家目录")
    cmd("projects", "查看宿主项目和版本绑定")
    cmd("doctor", "断网核验工程、动态库、地图挂载和路线，不启动节点").add_argument(
        "--dynamic", action="store_true", help="检查独立的动态避障候选版"
    )
    cmd("pack", "快捷备份当前地图与全部路线（同 map pack）")
    cmd("unpack", "快捷导入 Lite3 完整地图包（同 map unpack）")
    images = group("image", "检查 Jetson 已有 ROS 2 镜像")
    cmd("plan", "查看当前镜像及其继承关系", images)
    cmd("verify", "无网络、无设备、无项目挂载地核验镜像", images)
    cmd("mapping_view", "在有 X11 的终端打开正在建图的视图")
    cmd("status", "当前地图、运行版本、传感器及下一步").add_argument(
        "--fast", action="store_true", help="跳过话题采样"
    )
    audit_p = cmd("audit", "只读核对本地副本，无需 Docker")
    audit_p.add_argument("home", type=Path, nargs="?", default=Path.home())
    audit_p.add_argument("--html", type=Path, help="另存离线巡检路线图，不覆盖旧文件")
    cmd("init", "登记已核对的实验室地图 lab01 和巡检路线 patrol01，不启动服务")
    b = cmd("mapping", "开始新一轮 G2P5 建图")
    b.add_argument("-n", "--name", help="地图名称，默认按时间命名")
    b.add_argument("-s", "--silent", action="store_true", help="不打开 RViz")
    b.add_argument("-b", "--backup", action="store_true", help="保存后不切换")
    b.add_argument(
        "--height", type=float, default=0.497, help="站立时实测雷达安装高度，米，沿用原图 0.497"
    )
    cmd("stop_mapping", "结束建图，校验并登记").add_argument(
        "--abandon", action="store_true", help="容器退出后放弃登记，保留原文件"
    )
    maps = group("map", "地图管理")
    cmd("list", "列出地图和未登记的建图目录", maps)
    cmd("info", "校验地图和关联路线，查看活动图或指定图", maps).add_argument("name", nargs="?")
    add = cmd("add", "登记本机已有的 G2P5 地图并选用", maps)
    add.add_argument("name")
    add.add_argument("tag", help="原始建图目录名")
    cmd("use", "切换地图和所属路线", maps).add_argument("name")
    cmd("back", "回到上一张地图", maps)
    cmd("view", "显示当前地图和已选路线", maps)
    pack = cmd("pack", "备份地图和该图所有路线", maps)
    pack.add_argument("name", nargs="?")
    pack.add_argument("-o", "--output", type=Path)
    unpack = cmd("unpack", "导入可信的 Lite3 地图包", maps)
    unpack.add_argument("zip", type=Path)
    unpack.add_argument("-n", "--name")
    unpack.add_argument("-b", "--backup", action="store_true", help="只登记不激活")
    cmd("points", "用 Publish Point 打点，关闭窗口后保存为闭环").add_argument("name")
    routes = group("route", "当前地图的巡检路线")
    cmd("list", "列出路线和点数", routes)
    preview = cmd("preview", "导出可交互的离线地图，无需 ROS 或网络", routes)
    preview.add_argument("name", nargs="?")
    preview.add_argument("-o", "--output", type=Path)
    cmd("use", "选择 RViz 和预检默认路线", routes).add_argument("name")
    ar = cmd("add", "从当前地图的原始打点目录登记路线", routes)
    ar.add_argument("name")
    ar.add_argument("file", help="原始 JSON 文件名")
    cmd("localization", "启动当前地图的定位与 RViz").add_argument(
        "-s", "--silent", action="store_true", help="不打开 RViz"
    )
    cmd("obstacles", "只准备状态与前向 180° 避障点云")
    nav = group("nav", "准备、检查、执行或停止导航")
    cmd("default", "只读校验默认导航版本，不启动任何服务", nav)
    cmd("start", "默认准备连续转向与前向局部避障，不启用速度桥", nav).add_argument(
        "--dynamic", action="store_true", help="显式选择 12 月 15 日地面过滤与全局重规划实验版"
    )
    for key, desc in (
        ("check", "检查地图、路线、底盘、TF 和规划，不执行"),
        ("run", "指定路线，预检和现场确认后录包并执行"),
    ):
        sub = cmd(key, desc, nav)
        if key == "check":
            sub.add_argument("name", nargs="?")
        else:
            sub.add_argument("name", help="必填路线名")
        sub.add_argument("--resume", type=int, metavar="N", help="从中断位置接回第 N 点，标记分段")
    cmd("stop", "停止本工具的任务并核对速度桥", nav)
    cmd("down", "关闭本工具启动的导航、避障、状态、定位和地图窗口")
    return p


def audit(home, html=None):
    cat = Catalog(home, home / ".lite3")
    run, record = cat.lab(full=False)
    print("离线检查 · 只读\n地图", run.name, "· 二维栅格和路线 SHA-256 通过")
    print("路线", " → ".join([point["id"][3:] for point in record["waypoints"][:-1]] + ["1"]))
    print("12 月 14 日连续转向版", check_profile(cat.nav / "candidates" / FIXED), "个运行文件与清单一致")
    for path in [
        LAUNCH / (name + ".sh")
        for name in ("mapping", "mapping_view", "localization", "waypoints", "review", "obstacle")
    ]:
        require(path.is_file(), f"缺脚本 {path}")
    print("建图、定位、打点、状态和避障脚本存在")
    try:
        cat.lab()
    except (OSError, ValueError, RuntimeError) as exc:
        print("三维定位资料未通过完整检查，副本不可用于实机启动。", exc)
    else:
        print("地图所需文件齐全。仍需板上核对传感器、容器、定位和规划。")
    if html:
        from preview import export

        export(run, record, html, "lab01 / patrol01")
        print("已保存离线预览", html)
    print("未访问 Docker，未发运动指令。")


def status(svc, fast):
    cat = svc.cat
    name = cat.current()
    print("Lite3  |  亚克力板  |  当前地图", name or "未登记")
    print("默认导航", navigation_profile(), "· 静态全局规划、前向 180° 局部避障")
    if name:
        print(
            "来源",
            cat.get(verify=False).name,
            " 默认路线",
            read(cat.folder(name) / "selected.json") or "尚未打点",
        )
    if cat.pending.exists():
        print("建图待保存", read(cat.pending)["name"], "· lite3 stop_mapping")
    if svc.task.exists():
        print("任务记录", read(svc.task)["session"], "· lite3 nav stop")
    docs = containers()
    owned = read(svc.owner) if svc.owner.exists() else {}
    for title, key in (
        ("建图", MAPPING),
        ("定位", LOC),
        ("状态", REVIEW),
        ("避障", OBST),
        ("Nav2", NAV),
        ("速度桥", BRIDGE),
        ("录包", "l3-fullbag"),
    ):
        doc = docs.get(key)
        val = "未启动" if not doc else ("运行中" if running(doc) else "容器存在，未运行")
        if doc and key in (LOC, REVIEW, OBST, NAV) and owned.get(key) != doc["Id"]:
            val += "（外部启动）"
        print(title, val)
        if key in (LOC, NAV) and doc:
            print("  实际挂载", source(doc, "/map" if key == LOC else "/maps") or "未确认")
        if key == NAV and doc:
            print("  版本", source(doc, "/nav_runtime") or "未确认")
    if name:
        run = cat.get(verify=False)
        svc.matching(docs, run)
        if NAV in docs:
            ver = svc.profile(docs)
            svc.stack(docs, run, ver)
        elif OBST in docs:
            svc.verify(OBST, docs[OBST], run)
    if not fast:
        from probe import probe

        for key in (REVIEW, LOC):
            if running(docs.get(key)):
                for topic, result in probe(docs[key]["Id"]).items():
                    print(" ", topic, result)
                break
    if cat.pending.exists() or svc.task.exists() or BRIDGE in docs or MAPPING in docs:
        return
    if not name:
        print("首次登记原图用 lite3 init，或 lite3 map list")
    elif not cat.routes():
        print("下一步 lite3 points patrol01")
    elif LOC not in docs:
        print("下一步 lite3 localization")
    elif NAV not in docs:
        print("核对初始位姿后 lite3 nav start")
    else:
        print("下一步 lite3 nav check。容器运行状态不能代替路线预检。")


def list_maps(cat):
    registered = set()
    for name in cat.names():
        tag = read(cat.folder(name) / "map.json")["tag"]
        registered.add(tag)
        print(
            "*" if name == cat.current() else " ",
            name,
            tag,
            "默认路线",
            read(cat.folder(name) / "selected.json") or "无",
        )
    inputs = {cat.runs}
    if cat.layout:
        inputs.add(cat._legacy().runs)
    for path in sorted(p for parent in inputs for p in parent.glob("live_g2p5trial_*")):
        if TAG.fullmatch(path.name) and path.name not in registered:
            print("待核验", path.name)
    if not registered:
        print("未登记地图，可用 lite3 init 或 lite3 unpack 地图包.zip。")
    elif cat.current("previous"):
        print("可回退", cat.current("previous"), "· lite3 map back")


def describe(cat, name=None):
    from cloudcheck import check_clouds

    data = cat.summary(name)
    counts = check_clouds(Path(data["path"]))
    print("地图", data["name"], "·", "当前激活" if data["active"] else "未激活")
    print("独立数据目录", data["path"])
    print("来源", data["source_kind"], data["source"])
    print("已核对", data["file_count"], "个地图文件，共", data["size_bytes"], "字节")
    print("全局点云", counts["global.pcd"], "点，定位分块", len(counts) - 1, "个")
    print("默认路线", data["selected"] or "无")
    require(
        data["selected"] in data["routes"] if data["routes"] else data["selected"] is None,
        "默认路线引用不存在。",
    )
    for key in data["routes"]:
        _, route = cat.route(key, data["name"])
        print("已核对", key, len(route["waypoints"]) - 1, "点及返回起点")
    for file, digest in data["map_sha256"].items():
        print(file, digest)


def manage_map(svc, args):
    cat = svc.cat
    act = args.action
    if act == "view":
        return svc.view(cat.get())
    if act == "pack":
        name = args.name or cat.current()
        run = cat.get(name)
        routes = {r: cat.route(r, name)[1] for r in cat.routes(name)}
        if not args.output:
            cat.layout.backups.mkdir(parents=True, exist_ok=True)
        dest = (
            args.output or (cat.layout.backups / (name + time.strftime("-%Y%m%d-%H%M%S.zip")))
        ).absolute()
        portable.pack(run, routes, dest, name, selected=read(cat.folder(name) / "selected.json"))
        print("已保存地图和", len(routes), "条路线至", dest)
        return
    if act != "unpack" or not args.backup:
        svc.idle(containers(), switching=True)
    if act == "add":
        cat.register(args.name, cat.import_run(args.tag))
    elif act == "unpack":
        if args.name:
            label(args.name)
        name = cat.register_zip(args.zip, args.name, activate=not args.backup)
        print("已导入", name)
    elif act == "use":
        cat.switch(args.name)
    elif act == "back":
        prev = cat.current("previous")
        require(prev, "还没有上一张地图。")
        cat.switch(prev)
    print("当前地图", cat.current() or "未选")


def dispatch(svc, args):
    cat = svc.cat
    key = args.verb
    if key == "init":
        svc.idle(containers(), switching=True)
        cat.init_lab()
        print("已选 lab01，原始路线 patrol01。下一步 lite3 localization。")
    elif key == "doctor":
        from doctor import doctor

        svc.idle(containers(), switching=True)
        doctor(cat, args.dynamic)
    elif key == "setup":
        cat.layout.setup(args.source)
    elif key == "mapping_view":
        require(cat.pending.exists(), "没有建图记录。")
        session = read(cat.pending)
        require(
            session.get("cid")
            and mapping._check_live(cat, session["cid"], cat.run(session["tag"])) == "running",
            "未确认本次建图容器。",
        )
        mapping._viewer(cat, cat.run(session["tag"]))
    elif key == "map":
        manage_map(svc, args)
    elif key == "mapping":
        svc.idle(containers(), switching=True)
        mapping.start(
            cat, args.name or time.strftime("map-%Y%m%d-%H%M%S"), args.silent, args.backup, args.height
        )
    elif key == "stop_mapping":
        if args.abandon:
            mapping.abandon(cat)
        else:
            docs = containers()
            svc.idle_for_save(docs)
            mapping.stop(cat)
    elif key == "points":
        svc.points(args.name)
    elif key == "route":
        run = cat.get()
        if args.action == "use":
            path, _ = cat.route(args.name)
            write(cat.folder(cat.current()) / "selected.json", path.stem)
        else:
            require(
                Path(args.file).name == args.file and args.file.endswith(".json"),
                "只传当前图的 JSON 文件名。",
            )
            src = svc.waypoints / run.name / args.file
            if not src.is_file():
                src = cat.nav / "waypoints" / run.name / args.file
            require(not src.is_symlink(), "不接受链接文件。")
            print("已封环，点数", cat.add_route(args.name, read(src)))
        print("已选", args.name, "。已打开的 RViz 需关闭后 lite3 map view。")
    elif key == "localization":
        svc.localization(args.silent)
    elif key == "obstacles":
        svc.prepare(obstacles_only=True)
    elif key == "nav":
        if args.action == "start":
            svc.prepare(args.dynamic)
        else:
            mission.check(svc, args.name, args.resume, execute=args.action == "run")
    elif key == "down":
        svc.down()


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv and argv[0] in ("pack", "unpack"):
        argv.insert(0, "map")
    if len(argv) == 1 and argv[0] in ("map", "nav", "route", "image"):
        argv.append("--help")
    args = parser().parse_args(argv)
    if args.verb == "audit":
        return audit(args.home, args.html)
    w = Workspace(Path.home())
    if args.verb == "nav" and args.action == "default":
        profile = w.versions / navigation_profile()
        count = check_profile(profile)
        print("默认导航", profile.name, "·", count, "个运行文件 SHA-256 通过")
        print("NavFn 静态全局规划 · RPP 连续转向 · 前向 180° 局部避障")
        print("仅核验默认文件。实际运行版本请查看 lite3 status --fast。")
        return
    if args.verb == "projects":
        return w.report()
    if args.verb == "image" and args.action in ("plan", "verify"):
        return w.images(args.action)
    cat = Catalog(w.home, w.state, layout=w)
    svc = Services(cat)
    if args.verb in (None, "status"):
        return status(svc, getattr(args, "fast", False))
    if args.verb == "map" and args.action == "info":
        return describe(cat, args.name)
    if args.verb == "map" and args.action == "list":
        return list_maps(cat)
    if args.verb == "route" and args.action == "preview":
        from preview import export

        run = cat.get()
        path, route = cat.route(args.name)
        dest = args.output or Path(cat.current() + "-" + path.stem + ".html")
        export(run, route, dest, cat.current() + " / " + path.stem)
        print("已保存离线预览", dest.resolve())
        return
    if args.verb == "route" and args.action == "list":
        cat.get()
        current = read(cat.folder(cat.current()) / "selected.json")
        for r in cat.routes():
            print("*" if r == current else " ", r, len(cat.route(r)[1]["waypoints"]) - 1, "点，返回起点")
        if not current:
            print("暂无路线，请 lite3 points patrol01。")
        return
    require(
        sys.platform == "linux" and os.getuid() != 0, "请在 Jetson 上用普通项目用户运行，不要加 sudo。"
    )
    if args.verb == "nav" and args.action == "stop":
        return mission.stop(svc)
    if args.verb not in ("setup", "down", "map", "stop_mapping"):
        require(w.config.is_file(), "尚未接入现有工程，请先 lite3 setup。")
    with mission.exclusive(cat):
        dispatch(svc, args)


def interrupted(signum, frame):
    # Allow the first interrupt to unwind the recorder and shut down owned services.
    for sig in (signal.SIGTERM, signal.SIGINT, getattr(signal, "SIGHUP", None)):
        if sig:
            signal.signal(sig, signal.SIG_IGN)
    raise KeyboardInterrupt


if __name__ == "__main__":
    for sig in (signal.SIGTERM, signal.SIGINT, getattr(signal, "SIGHUP", None)):
        if sig:
            signal.signal(sig, interrupted)
    try:
        main()
    except BlockingIOError:
        sys.exit("另一条操作仍在执行，请先 lite3 status；停止任务用 lite3 nav stop。")
    except (KeyboardInterrupt, EOFError):
        sys.exit("操作收到中断。实机请用手柄核实停车，并检查 lite3 status。")
    except (OSError, RuntimeError, ValueError, KeyError, TypeError, sp.SubprocessError) as error:
        sys.exit("未完成 · " + str(error))
