"""Validate a Lightning-LM run and its Lite3 route without ROS or hardware."""

from copy import deepcopy
import hashlib
import math
from pathlib import Path, PurePosixPath
import stat

import yaml


def _check(path: Path, directory: bool = False) -> None:
    info = path.lstat()
    if (
        stat.S_ISLNK(info.st_mode)
        or getattr(info, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT
    ):
        raise ValueError(f"不接受符号链接或重解析点 {path}")
    if directory:
        if not stat.S_ISDIR(info.st_mode):
            raise ValueError(f"应为目录 {path}")
    elif not stat.S_ISREG(info.st_mode) or not info.st_size:
        raise ValueError(f"需要非空普通文件 {path}")


def _read(path: Path) -> bytes:
    _check(path)
    return path.read_bytes()


def _digest(path: Path) -> str:
    _check(path)
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


class _ConfigLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = super().construct_mapping(node, deep=deep)
        # A repeated image or map_path can resolve differently in the C++ loader.
        if len(result) != len(node.value):
            raise ValueError("YAML 含重复字段")
        return result


def _yaml(raw: bytes, name: str) -> dict:
    try:
        doc = yaml.load(raw, Loader=_ConfigLoader)
    except (yaml.YAMLError, RecursionError, OverflowError) as exc:
        raise ValueError(f"{name} 格式错误") from exc
    if not isinstance(doc, dict):
        raise ValueError(f"{name} 应为 YAML 字典")
    return doc


def _number(value, name: str) -> float:
    if type(value) in (int, float):
        try:
            if math.isfinite(value):
                return float(value)
        except OverflowError:
            pass
    raise ValueError(f"{name} 应为有限数值")


def _pgm(raw: bytes) -> tuple[int, int, memoryview]:
    pos = 0
    tokens = []
    while len(tokens) < 4:
        while pos < len(raw) and raw[pos : pos + 1].isspace():
            pos += 1
        if raw[pos : pos + 1] == b"#":
            pos = raw.index(b"\n", pos) + 1
            continue
        start = pos
        while pos < len(raw) and not raw[pos : pos + 1].isspace():
            pos += 1
        if start == pos or pos >= len(raw):
            raise ValueError("PGM 文件头不完整")
        tokens.append(raw[start:pos])
    if tokens[0] != b"P5" or tokens[3] != b"255" or not tokens[1].isdigit() or not tokens[2].isdigit():
        raise ValueError("地图必须是 8 位 P5 灰度图")
    width, height = int(tokens[1]), int(tokens[2])
    # Consume one separator only. The first pixel can itself be LF, space or '#'.
    pos += 2 if raw[pos : pos + 2] == b"\r\n" else 1
    pixels = memoryview(raw)[pos:]
    if min(width, height) <= 0 or len(pixels) != width * height:
        raise ValueError("PGM 尺寸与像素数量不符")
    return width, height, pixels


class _Grid:
    def __init__(self, run: Path):
        if not run.name or ".." in run.parts or "\\" in run.name or ":" in run.name:
            raise ValueError("地图目录无效或路径越界")
        self.folder = run / "data" / run.name
        for directory in reversed(self.folder.absolute().parents):
            _check(directory, directory=True)
        _check(self.folder, directory=True)
        config = _read(self.folder / "map.yaml")
        meta = _yaml(config, "map.yaml")
        if meta.get("image") not in ("map.pgm", "./map.pgm") or meta.get("mode", "trinary") != "trinary":
            raise ValueError("只支持同目录 map.pgm 三值栅格")
        raw = _read(self.folder / "map.pgm")
        self.width, self.height, self.pixels = _pgm(raw)
        for key, expected in (("width", self.width), ("height", self.height)):
            if key in meta and (type(meta[key]) is not int or meta[key] != expected):
                raise ValueError(f"map.yaml 的 {key} 与 PGM 不一致")
        origin = meta.get("origin")
        if not isinstance(origin, list) or len(origin) != 3:
            raise ValueError("地图原点须为 [x, y, yaw]")
        self.x, self.y, yaw = (_number(v, "origin") for v in origin)
        self.resolution = _number(meta.get("resolution"), "resolution")
        self.negate = _number(meta.get("negate"), "negate")
        self.free = _number(meta.get("free_thresh"), "free_thresh")
        occupied = _number(meta.get("occupied_thresh"), "occupied_thresh")
        if (
            yaw != 0
            or self.resolution <= 0
            or self.negate not in (0, 1)
            or not 0 < self.free < occupied <= 1
        ):
            raise ValueError("栅格须与打点程序兼容，请检查原点朝向、分辨率、反色和阈值")
        self.hashes = {
            "map.yaml": hashlib.sha256(config).hexdigest(),
            "map.pgm": hashlib.sha256(raw).hexdigest(),
        }

    def is_free(self, x: float, y: float) -> bool:
        col = (x - self.x) / self.resolution
        row = (y - self.y) / self.resolution
        if not (0 <= col < self.width and 0 <= row < self.height):
            return False
        pixel = self.pixels[(self.height - 1 - int(row)) * self.width + int(col)]
        return (pixel if self.negate else 255 - pixel) / 255 < self.free


def _tiles(raw: bytes, folder: PurePosixPath) -> list[str]:
    # The C++ reader uses getline and an exact marker comparison.
    lines = [line for line in raw.decode("utf-8").split("\n") if line]
    if (
        not lines
        or len(lines[0].split()) != 3
        or not all(math.isfinite(float(v)) for v in lines[0].split())
    ):
        raise ValueError("index.txt 原点无效")
    tiles = {}
    functional = False
    for line in lines[1:]:
        if line == "# functional points":
            functional = True
            continue
        fields = line.split()
        if functional:
            if len(fields) != 8 or not all(math.isfinite(float(v)) for v in fields[1:]):
                raise ValueError("index.txt 功能点格式错误")
            continue
        if len(fields) != 4:
            raise ValueError("index.txt 分块行格式错误")
        tile, gx, gy = map(int, fields[:3])
        if not all(-(2**31) <= v < 2**31 for v in (tile, gx, gy)):
            raise ValueError("index.txt 分块编号或网格坐标超出范围")
        name = f"{tile}.pcd"
        # Lightning opens <id>.pcd in the map directory, irrespective of field 4.
        if (
            tile < 0
            or name in tiles
            or PurePosixPath(fields[3]) not in (folder / name, PurePosixPath(name))
        ):
            raise ValueError(f"index.txt 分块重复或路径不匹配 {fields[3]}")
        tiles[name] = None
    if not tiles:
        raise ValueError("index.txt 没有地图分块")
    return list(tiles)


def inspect_run(run: Path, full: bool = True) -> dict[str, str]:
    """Return POSIX paths relative to run and their SHA-256. A grid alone is offline-only."""
    grid = _Grid(run)
    folder = PurePosixPath("data") / run.name
    result = {(folder / name).as_posix(): digest for name, digest in grid.hashes.items()}
    if not full:
        return result
    raw = _read(run / "lightning-live.yaml")
    system = _yaml(raw, "lightning-live.yaml").get("system")
    path = system.get("map_path") if isinstance(system, dict) else None
    if not isinstance(path, str) or PurePosixPath(path) != folder:
        raise ValueError("lightning-live.yaml 中 system.map_path 与地图目录不一致")
    result["lightning-live.yaml"] = hashlib.sha256(raw).hexdigest()
    index = _read(grid.folder / "index.txt")
    result[(folder / "index.txt").as_posix()] = hashlib.sha256(index).hexdigest()
    for name in ["global.pcd", *_tiles(index, folder)]:
        result[(folder / name).as_posix()] = _digest(grid.folder / name)
    tracks = sorted((run / "data").glob("path_*.txt"))
    if not tracks:
        raise ValueError("缺少建图轨迹 data/path_*.txt")
    for track in tracks:
        if "\\" in track.name or ":" in track.name:
            raise ValueError("轨迹文件名不合法")
        result[track.relative_to(run).as_posix()] = _digest(track)
    return result


def _points(record: dict) -> list[dict]:
    points = record.get("waypoints") if isinstance(record, dict) else None
    if (
        not isinstance(points, list)
        or len(points) < 2
        or not all(isinstance(point, dict) for point in points)
    ):
        raise ValueError("路线需要至少两个普通航点")
    return points


def _xy(point: dict) -> tuple[float, float]:
    return _number(point.get("x"), "x"), _number(point.get("y"), "y")


def validate_loop(run: Path, record: dict) -> None:
    """Check the same map, start pose, free cells and adjacent legs as the route runner."""
    points = _points(record)
    grid = _Grid(run)
    if record.get("frame_id") != "map" or record.get("map_sha256") != grid.hashes:
        raise ValueError("路线与当前地图的坐标系或 SHA-256 不一致")
    start = record.get("start")
    if len(points) < 3 or not isinstance(start, dict):
        raise ValueError("缺少闭环起点或普通航点不足")
    if (
        _xy(start) != _xy(points[0])
        or _xy(start) != _xy(points[-1])
        or _number(start.get("yaw"), "起点 yaw") != _number(points[-1].get("yaw"), "终点 yaw")
    ):
        raise ValueError("起点与 wp_1 或回程目标不匹配")
    previous = None
    for i, point in enumerate(points, 1):
        expected = f"wp_{i}" if i < len(points) else "return_to_start"
        if point.get("id") != expected:
            raise ValueError(f"第 {i} 项应为 {expected}")
        xy = _xy(point)
        if "yaw" in point:
            _number(point["yaw"], "yaw")
        if not grid.is_free(*xy):
            raise ValueError(f"{expected} 位于未知区、障碍格或地图外")
        if previous is not None and math.dist(previous, xy) <= 0.12:
            raise ValueError(f"到 {expected} 的间距须大于 0.12 米")
        previous = xy


def make_loop(run: Path, record: dict) -> dict:
    """Seal a recorded route once. Existing loops keep their original start yaw."""
    points = _points(record)
    try:
        result = deepcopy(record)
    except RecursionError as exc:
        raise ValueError("路线数据嵌套过深") from exc
    if points[-1].get("id") != "return_to_start":
        if "start" in record:
            raise ValueError("存在起点但缺少回程目标，请核对原路线")
        x, y = _xy(points[0])
        nx, ny = _xy(points[1])
        start = {"x": x, "y": y, "yaw": math.atan2(ny - y, nx - x)}
        result["start"] = start
        result["waypoints"].append({"id": "return_to_start", **start})
    validate_loop(run, result)
    return result
