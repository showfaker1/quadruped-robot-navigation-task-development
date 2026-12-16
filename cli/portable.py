"""Portable Lite3 map bundles. Never extract user-controlled paths directly."""

import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import stat
import struct
import tempfile
import zipfile
import zlib

from catalog import label
from mapdata import inspect_run, validate_loop


FORMAT = "lite3-map/1"
TAG = re.compile(r"live_g2p5trial_[0-9]{8}-[0-9]{6}-[0-9]{9}")
MIB = 1024 * 1024
MAX_ENTRIES = 4096
MAX_TOTAL = 8192 * MIB
MAX_ROUTES_BYTES = 16 * MIB


def _check(condition, reason):
    if not condition:
        raise ValueError(reason)


def _names(tag, name):
    _check(isinstance(tag, str) and TAG.fullmatch(tag), "不支持的建图运行目录名")
    label(name)


def _destination(folder):
    _check(".." not in folder.parts, "请使用不包含 .. 的输出目录")
    path = folder.absolute()
    for parent in (*reversed(path.parents), path):
        try:
            info = parent.lstat()
        except FileNotFoundError:
            break
        _check(
            stat.S_ISDIR(info.st_mode)
            and not getattr(info, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT,
            "目标目录不是普通目录，或包含链接",
        )
    path.mkdir(parents=True, exist_ok=True)


def _member_limit(key, tag):
    # A positive list also excludes absolute paths, ../, drive letters and
    # Windows backslashes. Route JSON is decoded in memory, never extracted.
    if key in ("manifest.json", "run/lightning-live.yaml"):
        return 2 * MIB
    if key.startswith("routes/") and key.endswith(".json"):
        label(key[7:-5])
        return 4 * MIB
    if re.fullmatch(r"run/data/path_[A-Za-z0-9_-]{1,96}\.txt", key):
        return 256 * MIB
    prefix = f"run/data/{tag}/"
    if key.startswith(prefix):
        part = key[len(prefix) :]
        if part == "map.yaml":
            return MIB
        if part == "map.pgm":
            return 128 * MIB
        if part == "index.txt":
            return 8 * MIB
        if re.fullmatch(r"(global|[0-9]{1,16})\.pcd", part):
            return 4096 * MIB
    raise ValueError(f"不允许的地图包成员 {key!r}")


def _check_sizes(sizes, tag):
    _check(
        len(sizes) <= MAX_ENTRIES and sum(sizes.values()) <= MAX_TOTAL, "地图包超过文件数或解压大小上限"
    )
    _check(len(set(k.casefold() for k in sizes)) == len(sizes), "地图包成员重名")
    _check(
        sum(v for k, v in sizes.items() if k.startswith("routes/")) <= MAX_ROUTES_BYTES, "路线总大小超限"
    )
    for key, size in sizes.items():
        _check(0 < size <= _member_limit(key, tag), f"空文件或成员过大 {key!r}")


def _encode(data):
    try:
        return json.dumps(
            data, ensure_ascii=False, sort_keys=True, allow_nan=False, separators=(",", ":")
        ).encode("utf-8")
    except (RecursionError, TypeError) as exc:
        raise ValueError("地图或路线无法编码为 JSON") from exc


def _decode(payload):
    def unique(pairs):
        result = dict(pairs)
        _check(len(result) == len(pairs), "JSON 字段重复")
        return result

    value = json.loads(payload.decode("utf-8"), object_pairs_hook=unique)
    _check(isinstance(value, dict), "需要 JSON 对象")
    _encode(value)  # Reject non-finite numbers and invalid Unicode, even in metadata.
    return value


def _transfer(src, dst, size, digest, key):
    # Hash exactly what is stored, including when a source changes during pack.
    sha = hashlib.sha256()
    remaining = size
    while remaining:
        block = src.read(min(remaining, MIB))
        _check(block, f"文件不完整 {key!r}")
        sha.update(block)
        dst.write(block)
        remaining -= len(block)
    _check(not src.read(1) and sha.hexdigest() == digest, f"校验失败 {key!r}")


def copy_run(run: Path, payload: Path) -> tuple[Path, dict[str, str]]:
    """Copy only a validated map into new, caller-owned private staging space."""
    _check(TAG.fullmatch(run.name), "建图目录名不合法")
    files = inspect_run(run)
    sizes = {key: (run / key).stat().st_size for key in files}
    _destination(payload)
    _check(shutil.disk_usage(payload).free >= sum(sizes.values()), "可用空间不足，无法归档地图")
    target = payload / run.name
    target.mkdir()
    for key, digest in files.items():
        src, dest = run / key, target / key
        dest.parent.mkdir(parents=True, exist_ok=True)
        _check(src.is_file() and not src.is_symlink(), "建图目录在归档过程中发生变化")
        with src.open("rb") as source, dest.open("xb") as sink:
            _transfer(source, sink, sizes[key], digest, key)
    _check(inspect_run(target) == files, "归档副本校验失败，未登记")
    return target, files


def pack(run: Path, routes: dict[str, dict], dest: Path, name: str, selected: str | None = None) -> None:
    """Publish a new ZIP only after every source hash has been verified."""
    run, dest = Path(run), Path(dest)
    _names(run.name, name)
    _check(not run.is_symlink(), "拒绝打包链接目录")
    if dest.is_symlink() or dest.exists():
        raise FileExistsError(f"备份已存在，请更换文件名 {dest}")
    _check(isinstance(routes, dict), "路线清单格式错误")
    if selected is None:
        selected = next(iter(routes), None)
    if selected is not None:
        _check(label(selected) in routes, "所选路线未包含在导出清单中")
    files = {"run/" + path: sha for path, sha in inspect_run(run, full=True).items()}
    sizes = {key: (run / key[4:]).stat().st_size for key in files}
    encoded = {}
    for alias, record in routes.items():
        label(alias)
        validate_loop(run, record)
        key = f"routes/{alias}.json"
        encoded[key] = _encode(record)
        files[key] = hashlib.sha256(encoded[key]).hexdigest()
        sizes[key] = len(encoded[key])
    manifest = _encode(dict(format=FORMAT, run=run.name, name=name, files=files, selected=selected))
    sizes["manifest.json"] = len(manifest)
    _check_sizes(sizes, run.name)
    _destination(dest.parent)
    with tempfile.TemporaryDirectory(dir=dest.parent, prefix=".lite3-pack-") as tmp:
        scratch = Path(tmp) / "new.zip"
        with zipfile.ZipFile(scratch, "x", compression=zipfile.ZIP_DEFLATED, compresslevel=3) as z:
            z.writestr("manifest.json", manifest)
            for key, digest in sorted(files.items()):
                if key in encoded:
                    z.writestr(key, encoded[key])
                else:
                    source = run / key[4:]
                    _check(not source.is_symlink() and source.is_file(), "地图文件已变更")
                    with source.open("rb") as src, z.open(key, "w", force_zip64=True) as dst:
                        _transfer(src, dst, sizes[key], digest, key)
        # Publish without replacing a previous backup, even for concurrent exports.
        if os.name == "nt":
            scratch.rename(dest)
        else:
            os.link(scratch, dest)


def _inventory(z):
    entries = z.infolist()
    _check(1 < len(entries) <= MAX_ENTRIES, "地图包文件数量异常")
    sizes = {}
    for entry in entries:
        key = entry.filename
        _check(key == entry.orig_filename and key not in sizes, "非法或重复的 ZIP 文件名")
        kind = stat.S_IFMT(entry.external_attr >> 16)
        _check(
            kind in (0, stat.S_IFREG)
            and not entry.is_dir()
            and not entry.flag_bits & 1
            and entry.compress_type in (zipfile.ZIP_STORED, zipfile.ZIP_DEFLATED),
            "拒绝链接、目录、加密或非标准成员",
        )
        sizes[key] = entry.file_size
    _check(0 < sizes.get("manifest.json", 0) <= 2 * MIB, "缺少地图清单或清单过大")
    manifest = _decode(z.read("manifest.json"))
    _check(
        set(manifest) - {"selected"} == {"format", "name", "run", "files"}
        and manifest["format"] == FORMAT,
        "地图包版本或清单格式不兼容",
    )
    _names(manifest["run"], manifest["name"])
    _check_sizes(sizes, manifest["run"])
    files = manifest["files"]
    _check(
        isinstance(files, dict) and set(files) == set(sizes) - {"manifest.json"}, "清单与实际文件不一致"
    )
    _check(
        all(isinstance(v, str) and re.fullmatch("[a-f0-9]{64}", v) for v in files.values()),
        "清单校验值格式错误",
    )
    # Original lite3-map/1 bundles did not have a preferred route.
    if manifest.get("selected") is not None:
        selected = label(manifest["selected"])
        _check(f"routes/{selected}.json" in files, "地图包中缺少所选路线")
    return manifest


def unpack(src: Path, runs: Path) -> tuple[Path, dict[str, dict], str]:
    """Publish a validated map. Catalog.register selects the first returned route."""
    src, runs = Path(src), Path(runs)
    _check(
        src.is_file() and not src.is_symlink() and not runs.is_symlink(),
        "导入需要普通 ZIP 文件和真实地图目录",
    )
    _check(src.stat().st_size <= MAX_TOTAL + 64 * MIB, "压缩包过大")
    try:
        with zipfile.ZipFile(src) as z:
            manifest = _inventory(z)
            target = runs / manifest["run"]
            routes = {}
            expected = {k[4:]: v for k, v in manifest["files"].items() if k.startswith("run/")}
            _destination(runs)
            _check(
                shutil.disk_usage(runs).free >= sum(i.file_size for i in z.infolist()),
                "解压到临时目录的可用空间不足",
            )
            with tempfile.TemporaryDirectory(dir=runs, prefix=".lite3-import-") as tmp:
                stage = Path(tmp) / target.name
                stage.mkdir()
                for key, digest in manifest["files"].items():
                    if key.startswith("routes/"):
                        data = z.read(key)
                        _check(hashlib.sha256(data).hexdigest() == digest, "路线校验失败")
                        routes[key[7:-5]] = _decode(data)
                        continue
                    path = stage / key[4:]
                    path.parent.mkdir(parents=True, exist_ok=True)
                    with z.open(key, "r") as source, path.open("xb") as sink:
                        _transfer(source, sink, z.getinfo(key).file_size, digest, key)
                _check(inspect_run(stage, full=True) == expected, "地图有多余文件或缺项")
                for record in routes.values():
                    validate_loop(stage, record)
                selected = manifest.get("selected")
                if selected is not None:
                    routes = {selected: routes.pop(selected), **routes}
                _check(not target.is_symlink(), "拒绝导入到链接目录")
                if target.exists():
                    _check(
                        inspect_run(target, full=True) == expected, "已有同名建图目录但内容不同，未覆盖"
                    )
                else:
                    stage.rename(target)
                return target, routes, manifest["name"]
    except (
        zipfile.BadZipFile,
        zipfile.LargeZipFile,
        EOFError,
        RuntimeError,
        OverflowError,
        struct.error,
        zlib.error,
    ) as exc:
        raise ValueError(f"无法读取地图包 {exc}") from exc
