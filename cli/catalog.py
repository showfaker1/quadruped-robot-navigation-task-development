"""Manage map snapshots and their routes. Preserve Lightning's original run name."""

from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import re
import tempfile
import uuid

from mapdata import inspect_run, make_loop, validate_loop

LAB = "live_g2p5trial_20261201-201328-480516611"
PATROL = "loop_route_20261201_202939_116285.json"
PATROL_SHA = "dd8800b9e42b0a236e76594e0030d8b17db1381a03eb2986ea39b95b6edc1bf8"
# Canonical JSON of that same file. ZIP packing sorts object keys.
PATROL_JSON_SHA = "53fda08d3c0f96d7ddea5d03347571425cc1d47f6e45a17a6bc8f119b7e9af6c"
TAG = re.compile(r"live_g2p5trial_\d{8}-\d{6}-\d{9}")


def require(ok, why):
    if not ok:
        raise ValueError(why)


def label(name):
    require(
        isinstance(name, str)
        and re.fullmatch(r"[A-Za-z0-9_\u4e00-\u9fff][A-Za-z0-9_\u4e00-\u9fff-]{0,47}", name)
        and name not in {"active", "previous"},
        "名称请用 1～48 位中文、字母、数字、下划线或短横线，勿用 active、previous。",
    )
    return name


def read(path):
    with path.open(encoding="utf-8") as file:
        return json.load(file)


def write(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    pending = None
    try:
        with tempfile.NamedTemporaryFile(dir=path.parent, mode="w", encoding="utf-8", delete=False) as f:
            pending = Path(f.name)
            json.dump(value, f, ensure_ascii=False, allow_nan=False, indent=2)
            f.write("\n")
            f.flush()
            os.fsync(f.fileno())
        os.replace(pending, path)
    finally:
        if pending is not None:
            pending.unlink(missing_ok=True)


def grid(run):
    return run / "data" / run.name


class Catalog:
    def __init__(self, home, state, layout=None):
        self.home, self.state = home.resolve(), state.resolve()
        self.layout = layout
        if layout is not None:
            self.maps, self.light, self.nav, self.runs = (
                Path(layout.maps),
                Path(layout.light),
                Path(layout.nav),
                Path(layout.runs),
            )
        else:
            self.maps = self.state / "maps"
            self.light = self.home / "lite3_lightning_wlr722_20261130"
            self.nav = self.home / "lite3_nav2_20261201"
            self.runs = self.light / "runs"
        self.pending = self.state / "mapping.json"

    def run(self, tag):
        require(
            isinstance(tag, str) and TAG.fullmatch(tag),
            "需要 G2P5 建图目录名，不能用定位输出目录或旧 OctoMap。",
        )
        run = self.runs / tag
        require(run.is_dir() and not run.is_symlink(), f"原始地图目录不存在或是软链接 {run}")
        return run

    def _legacy(self):
        home = getattr(self.layout, "legacy_home", None)
        if home is None:
            return self
        original = Catalog(Path(home), self.state)
        if getattr(self.layout, "bindings", None):
            original.light, original.nav = self.light, self.nav
            original.runs = self.light / "runs"
        return original

    def import_run(self, tag):
        """Only explicit imports may fall back to pre-v2 mapping runs."""
        require(isinstance(tag, str) and TAG.fullmatch(tag), "建图目录名不合法")
        candidate = self.runs / tag
        if candidate.exists() or candidate.is_symlink():
            return self.run(tag)
        return self._legacy().run(tag)

    def folder(self, name):
        return self.maps / label(name)

    def current(self, key="active"):
        require(key in ("active", "previous"), "未知地图指针")
        link = self.maps / key
        if not link.is_symlink():
            require(not link.exists(), f"地图指针被普通文件或目录占用 {link}")
            return None
        return label(os.readlink(link))

    def names(self):
        if not self.maps.is_dir():
            return []
        return sorted(
            p.name
            for p in self.maps.iterdir()
            if not p.is_symlink() and not p.name.startswith(".") and (p / "map.json").is_file()
        )

    def get(self, name=None, verify=True):
        name = name or self.current()
        require(name, "未选地图。首次使用执行 lite3 init，或 lite3 map list 查看可用地图。")
        folder = self.folder(name)
        manifest = folder / "map.json"
        require(
            not folder.is_symlink() and manifest.is_file() and not manifest.is_symlink(),
            f"未登记地图或目录指向异常 {name}",
        )
        meta = read(manifest)
        require(
            isinstance(meta, dict)
            and isinstance(meta.get("tag"), str)
            and TAG.fullmatch(meta["tag"])
            and isinstance(meta.get("files"), dict),
            f"{name} 的地图登记信息损坏",
        )
        if meta.get("storage") == "payload":
            run = folder / "payload" / meta["tag"]
            require(
                not run.parent.is_symlink() and run.is_dir() and not run.is_symlink(),
                f"{name} 的归档地图缺失或指向异常",
            )
        else:
            require(self.layout is None, "旧版外链地图需重新归档")
            run = self.run(meta["tag"])
            require(
                folder.joinpath("run").is_symlink() and (folder / "run").resolve() == run.resolve(),
                "登记目录指向改变，禁止继续。",
            )
        if verify:
            require(
                inspect_run(run) == meta["files"],
                f"{name} 的地图文件有变化，请检查后以新名称登记，原记录不覆盖。",
            )
        return run

    def matches(self, name, run):
        """Check both the original run name and the full set of registered digests."""
        saved = self.get(name)
        if saved.name != run.name:
            return False
        return saved == run or inspect_run(run) == read(self.folder(name) / "map.json")["files"]

    def summary(self, name=None):
        name = name or self.current()
        run = self.get(name)
        folder = self.folder(name)
        meta = read(folder / "map.json")
        sizes = {key: (run / key).stat().st_size for key in meta["files"]}
        return dict(
            name=name,
            tag=run.name,
            path=str(run),
            selected=read(folder / "selected.json"),
            routes=self.routes(name),
            source=meta.get("source", str(run)),
            source_kind=meta.get("source_kind", "run"),
            size_bytes=sum(sizes.values()),
            file_count=len(sizes),
            file_sizes=sizes,
            active=self.current() == name,
            previous=self.current("previous") == name,
            map_sha256={
                Path(k).name: v
                for k, v in meta["files"].items()
                if Path(k).name in ("map.pgm", "map.yaml")
            },
        )

    def _available(self, name):
        folder = self.folder(name)
        require(not folder.exists() and not folder.is_symlink(), f"地图名 {name} 已存在，请另取名称。")
        return folder

    @contextmanager
    def _staging(self):
        from portable import _destination

        _destination(self.maps)
        with tempfile.TemporaryDirectory(dir=self.maps, prefix=".register-") as tmp:
            entry = Path(tmp) / "new"
            (entry / "routes").mkdir(parents=True)
            yield entry

    def _commit(self, entry, name, run, files, routes, activate, source, source_kind):
        """Publish a complete folder; on failed activation move it back to staging."""
        require(isinstance(routes, dict), "路线清单格式错误")
        if self.layout is not None:
            from cloudcheck import check_clouds

            check_clouds(run)
        for key, rec in routes.items():
            label(key)
            validate_loop(run, rec)
            write(entry / "routes" / (key + ".json"), rec)
        write(entry / "selected.json", next(iter(routes), None))
        write(
            entry / "map.json",
            dict(
                tag=run.name,
                files=files,
                source=str(source.absolute()),
                source_kind=source_kind,
                storage="payload" if (entry / "payload").is_dir() else "link",
            ),
        )
        folder = self._available(name)
        entry.rename(folder)
        if activate:
            try:
                self.switch(name)
            except BaseException:
                folder.rename(entry)
                raise

    def register(self, name, run, routes=None, activate=True):
        from portable import copy_run

        self._available(name)
        source = self if run.parent == self.runs else self._legacy()
        require(run == source.run(run.name), "仅接受本机 G2P5 runs 下的原始地图。")
        with self._staging() as entry:
            if self.layout is not None:
                saved, files = copy_run(run, entry / "payload")
            else:
                saved, files = run, inspect_run(run)
                (entry / "run").symlink_to(run, target_is_directory=True)
            self._commit(entry, name, saved, files, routes or {}, activate, run, "run")

    def register_zip(self, src, name=None, activate=True):
        """Check and publish the archive without writing to the mapping workspace."""
        from portable import unpack

        if name is not None:
            self._available(name)
        with self._staging() as entry:
            run, routes, original = unpack(src, entry / "payload")
            name = original if name is None else name
            self._commit(entry, name, run, inspect_run(run), routes, activate, Path(src), "zip")
            return name

    def pointer(self, key, name):
        require(key in ("active", "previous"), "未知地图指针")
        src = self.maps / ("." + uuid.uuid4().hex)
        dest = self.maps / key
        require(dest.is_symlink() or not dest.exists(), f"{key} 被占用，未覆盖")
        src.symlink_to(label(name), target_is_directory=True)
        try:
            os.replace(src, dest)
        finally:
            src.unlink(missing_ok=True)

    def switch(self, name):
        self.get(name)
        keys = self.routes(name)
        selected = read(self.folder(name) / "selected.json")
        require(
            selected in keys if keys else selected is None, f"{name} 的默认路线缺失，请检查路线文件。"
        )
        for key in keys:
            self.route(key, name)
        old = self.current()
        if name != old:
            if old:
                prior = self.current("previous")
                self.pointer("previous", old)
            try:
                self.pointer("active", name)
            except BaseException:
                if old:
                    if prior is None:
                        (self.maps / "previous").unlink(missing_ok=True)
                    else:
                        self.pointer("previous", prior)
                raise

    def routes(self, name=None):
        folder = self.folder(name or self.current()) / "routes"
        require(not folder.is_symlink(), "路线目录不得是链接")
        return sorted(p.stem for p in folder.glob("*.json"))

    def route(self, key=None, name=None):
        name = name or self.current()
        run = self.get(name, verify=False)
        folder = self.folder(name)
        require(not (folder / "routes").is_symlink(), "路线目录不得是链接")
        key = key or read(folder / "selected.json")
        require(key, "本地图还没有路线。执行 lite3 points patrol01 在 RViz 打点。")
        path = folder / "routes" / (label(key) + ".json")
        require(
            path.is_file() and not path.is_symlink(), f"{name} 没有路线 {key}，执行 lite3 route list。"
        )
        r = read(path)
        validate_loop(run, r)
        return path, r

    def add_route(self, key, record):
        run = self.get()
        folder = self.folder(self.current())
        path = folder / "routes" / (label(key) + ".json")
        require(not path.parent.is_symlink(), "路线目录不得是链接")
        require(not path.exists() and not path.is_symlink(), f"路线 {key} 已存在，请换名称")
        rec = make_loop(run, record)
        validate_loop(run, rec)
        write(path, rec)
        write(folder / "selected.json", key)
        return len(rec["waypoints"]) - 1

    def lab(self, full=True):
        run = self.run(LAB)
        inspect_run(run, full=full)
        path = self.nav / "waypoints" / LAB / PATROL
        require(
            hashlib.sha256(path.read_bytes()).hexdigest() == PATROL_SHA,
            "原巡检路线校验不一致，请用 map add 和 route add 显式导入。",
        )
        record = read(path)
        validate_loop(run, record)
        return run, record

    def init_lab(self):
        """Register the known lab once. Never replace a user's existing alias."""
        source = self._legacy()
        name, key = "lab01", "patrol01"
        if name not in self.names():
            run, route = source.lab()
            self.register(name, run, {key: route})
            return
        saved = self.get(name)
        _, recorded = self.route(key, name)
        if self.layout is not None:
            # get() checked the entire snapshot. The pinned route includes the
            # map hash pair checked by route(). Old runs may be partially archived.
            raw = json.dumps(recorded, ensure_ascii=False, sort_keys=True).encode()
            same = saved.name == LAB and hashlib.sha256(raw).hexdigest() == PATROL_JSON_SHA
        else:
            run, route = source.lab()
            same = self.matches(name, run) and recorded == route
        require(same, "已有 lab01 内容不同，未覆盖。")
        self.switch(name)
