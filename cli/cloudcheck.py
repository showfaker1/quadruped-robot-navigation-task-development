"""Read-only PCD structural checks for Lightning maps. No ROS or PCL required."""

import math
import mmap
import os
from pathlib import Path, PurePosixPath
import struct

from mapdata import _check, _read, _tiles


def _positive(token: str) -> int:
    if not token.isdigit() or not 0 < int(token) <= 0xFFFFFFFF:
        raise ValueError(f"非法点云维度或数量 {token!r}")
    return int(token)


def _header(stream):
    fields = {}
    remaining = 16384
    while True:
        raw = stream.readline(remaining + 1)
        remaining -= len(raw)
        if remaining < 0 or not raw.endswith(b"\n"):
            raise ValueError("PCD 头不完整或过长")
        line = raw.decode("ascii").partition("#")[0].split()
        if not line:
            continue
        key, values = line[0], line[1:]
        if key in fields or not values:
            raise ValueError(f"重复或空的 PCD 头字段 {key}")
        fields[key] = values
        if key == "DATA":
            break
    for key in ("VERSION", "WIDTH", "HEIGHT", "POINTS", "DATA"):
        if len(fields.get(key, ())) != 1:
            raise ValueError(f"PCD 缺少或损坏的 {key}")
    if fields["VERSION"][0] not in (".7", "0.7"):
        raise ValueError("需要 PCD 0.7 格式")
    names = fields.get("FIELDS", [])
    if len(set(names)) != len(names) or not {"x", "y", "z"} <= set(names):
        raise ValueError("PCD 需要唯一的 x、y、z 字段")
    sizes = [_positive(v) for v in fields.get("SIZE", [])]
    kinds = fields.get("TYPE", [])
    counts = [_positive(v) for v in fields.get("COUNT", ["1"] * len(names))]
    if not len(names) == len(sizes) == len(kinds) == len(counts):
        raise ValueError("FIELDS、SIZE、TYPE、COUNT 列数不匹配")
    for name, size, kind, count in zip(names, sizes, kinds, counts):
        if kind not in ("F", "I", "U") or size not in ((4, 8) if kind == "F" else (1, 2, 4, 8)):
            raise ValueError(f"不支持的字段类型 {name} {kind}{size}")
        if name in ("x", "y", "z") and count != 1:
            raise ValueError("坐标字段必须是标量")
    points = _positive(fields["POINTS"][0])
    if points != _positive(fields["WIDTH"][0]) * _positive(fields["HEIGHT"][0]):
        raise ValueError("WIDTH × HEIGHT 与 POINTS 不符")
    if "VIEWPOINT" in fields and (
        len(fields["VIEWPOINT"]) != 7 or not all(math.isfinite(float(v)) for v in fields["VIEWPOINT"])
    ):
        raise ValueError("VIEWPOINT 不是有限的七维位姿")
    stride = sum(s * c for s, c in zip(sizes, counts))
    return fields["DATA"][0], points, stride, counts, kinds, sizes


def _lzf(stream, remaining, expected):
    if remaining < 9:
        raise ValueError("压缩头或压缩流缺失")
    stored, expanded = struct.unpack("<II", stream.read(8))
    if stored != remaining - 8 or expanded != expected:
        raise ValueError("PCD 压缩长度或原始长度不符")
    # Validate tokens without expanding the cloud. Each back-reference must
    # reach an already-emitted byte. LZF permits overlaps after that first byte.
    pos = stream.tell()
    end = pos + stored
    emitted = 0
    with mmap.mmap(stream.fileno(), 0, access=mmap.ACCESS_READ) as raw:
        while pos < end:
            marker = raw[pos]
            pos += 1
            if marker < 32:
                pos += marker + 1
                emitted += marker + 1
            else:
                length = marker >> 5
                if pos + (length == 7) >= end:
                    raise ValueError("LZF 引用被截断")
                if length == 7:
                    length += raw[pos]
                    pos += 1
                distance = ((marker & 31) << 8) + raw[pos] + 1
                pos += 1
                if distance > emitted:
                    raise ValueError("LZF 引用越界")
                emitted += length + 2
            if pos > end or emitted > expected:
                raise ValueError("LZF 数据越界")
    if emitted != expected:
        raise ValueError("LZF 展开长度与点数不符")


def _ascii(stream, points, counts, kinds, sizes):
    rows = 0
    while raw := stream.readline(1024 * 1024 + 1):
        if len(raw) > 1024 * 1024:
            raise ValueError("ASCII 点云单行过长")
        values = raw.decode("ascii").split()
        if not values:
            continue
        rows += 1
        if len(values) != sum(counts) or rows > points:
            raise ValueError("ASCII 点云行或列数量有误")
        tokens = iter(values)
        for count, kind, size in zip(counts, kinds, sizes):
            for _ in range(count):
                token = next(tokens)
                if kind == "F":
                    if not math.isfinite(float(token)):
                        raise ValueError("ASCII 点云含非有限数值")
                else:
                    lower = -(1 << (8 * size - 1)) if kind == "I" else 0
                    if not lower <= int(token) < lower + (1 << (8 * size)):
                        raise ValueError("ASCII 点云整数字段越界")
    if rows != points:
        raise ValueError("ASCII 点云行数不足")


def _count(path: Path) -> int:
    _check(path)
    with path.open("rb") as stream:
        mode, points, stride, counts, kinds, sizes = _header(stream)
        remaining = os.fstat(stream.fileno()).st_size - stream.tell()
        if mode == "binary_compressed":
            _lzf(stream, remaining, stride * points)
        elif mode == "binary":
            if remaining != stride * points:
                raise ValueError("二进制点云字节长度不符")
        elif mode == "ascii":
            _ascii(stream, points, counts, kinds, sizes)
        else:
            raise ValueError(f"不支持的 PCD 编码 {mode}")
    return points


def check_clouds(run: Path) -> dict[str, int]:
    """Map each PCD basename to its own point count. Tiles can be downsampled."""
    if not run.name or ".." in run.parts or "\\" in run.name or ":" in run.name:
        raise ValueError("建图目录名无效")
    folder = run / "data" / run.name
    for parent in reversed(folder.absolute().parents):
        _check(parent, directory=True)
    _check(folder, directory=True)
    tiles = _tiles(_read(folder / "index.txt"), PurePosixPath("data") / run.name)
    counts = {}
    for name in ["global.pcd", *tiles]:
        try:
            counts[name] = _count(folder / name)
        except ValueError as exc:
            raise ValueError(f"{name} 点云无效，{exc}") from exc
    return counts
