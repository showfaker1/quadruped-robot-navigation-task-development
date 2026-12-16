"""Record ordered points from the original G2P5 map."""

import argparse
import hashlib
import io
import json
import math
import os
from pathlib import Path
import tempfile

from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
import yaml


def pgm_token(stream):
    """Read a PGM header token and its trailing whitespace."""
    while character := stream.read(1):
        if character == b"#":
            stream.readline()
        elif not character.isspace():
            word = bytearray(character)
            while character := stream.read(1):
                if character.isspace():
                    return bytes(word)
                word.extend(character)
    raise ValueError("PGM 文件头不完整")


class Grid:
    def __init__(self, map_file):
        yaml_bytes = map_file.read_bytes()
        metadata = yaml.safe_load(yaml_bytes)
        image = Path(metadata["image"])
        if image.is_absolute() or image != Path(image.name):
            raise ValueError("地图图片须和 YAML 放在同一目录")
        pgm_bytes = map_file.with_name(image.name).read_bytes()
        self.fingerprints = {
            map_file.name: hashlib.sha256(yaml_bytes).hexdigest(),
            image.name: hashlib.sha256(pgm_bytes).hexdigest(),
        }
        self.resolution = float(metadata["resolution"])
        self.origin_x, self.origin_y, yaw = map(float, metadata["origin"])
        self.negate = bool(int(metadata["negate"]))
        self.free_threshold = float(metadata["free_thresh"])
        if (
            metadata.get("mode", "trinary") != "trinary"
            or yaw != 0
            or not all(map(math.isfinite, (self.origin_x, self.origin_y, self.resolution)))
            or self.resolution <= 0
            or not 0 < self.free_threshold < float(metadata["occupied_thresh"]) <= 1
        ):
            raise ValueError("需使用原始 G2P5 地图的三值、无旋转栅格配置")
        stream = io.BytesIO(pgm_bytes)
        if pgm_token(stream) != b"P5":
            raise ValueError("地图图片须为 P5 二进制格式")
        self.width, self.height = int(pgm_token(stream)), int(pgm_token(stream))
        if pgm_token(stream) != b"255":
            raise ValueError("地图图片须为 8 位灰度")
        self.pixels = stream.read()
        if self.width <= 0 or self.height <= 0 or len(self.pixels) != self.width * self.height:
            raise ValueError("地图图片尺寸与数据不符")

    def is_free(self, x, y):
        if not (
            self.origin_x <= x < self.origin_x + self.width * self.resolution
            and self.origin_y <= y < self.origin_y + self.height * self.resolution
        ):
            return False
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        if not (0 <= col < self.width and 0 <= row < self.height):
            return False
        pixel = self.pixels[(self.height - 1 - row) * self.width + col]
        occupancy = (pixel if self.negate else 255 - pixel) / 255
        return occupancy < self.free_threshold


def save_json(path, payload):
    pending = None
    try:
        with tempfile.NamedTemporaryFile("w", encoding="utf-8", suffix=".tmp",
                                         dir=path.parent, delete=False) as output:
            pending = Path(output.name)
            json.dump(payload, output, ensure_ascii=False, indent=2, allow_nan=False)
            output.write("\n")
            output.flush()
            os.fsync(output.fileno())
        pending.replace(path)
    finally:
        if pending is not None:
            pending.unlink(missing_ok=True)


class PointRecorder(Node):
    def __init__(self, grid, output, click_topic="/clicked_point"):
        super().__init__("lite3_waypoint_recorder")
        self.grid = grid
        self.output = output
        self.route = {"id": output.stem, "frame_id": "map",
                      "map_sha256": grid.fingerprints, "waypoints": []}
        with output.open("x", encoding="utf-8") as file:
            json.dump(self.route, file, indent=2, allow_nan=False)
        self.create_subscription(PointStamped, click_topic, self.save_click,
                                 qos_profile_sensor_data)

    def save_click(self, click):
        x, y = click.point.x, click.point.y
        if click.header.frame_id != "map" or not all(map(math.isfinite, (x, y))):
            print("跳过此点。请将 RViz 的 Fixed Frame 设为 map。", flush=True)
            return
        if not self.grid.is_free(x, y):
            print(f"跳过 ({x:.3f}, {y:.3f})。请点击地图中的空闲区。", flush=True)
            return
        current = self.route["waypoints"]
        if current and math.hypot(x - current[-1]["x"], y - current[-1]["y"]) < 0.01:
            print("该点与上一点重合，已跳过。", flush=True)
            return
        number = len(current) + 1
        updated = {**self.route, "waypoints": [*current, {"id": f"wp_{number}", "x": x, "y": y}]}
        save_json(self.output, updated)
        self.route = updated
        print(f"已保存航点 {number}  x={x:.3f} m  y={y:.3f} m", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--click-topic", default="/clicked_point")
    parser.add_argument("--marker-topic")
    args = parser.parse_args()
    grid = Grid(args.map)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    recorder = None
    marker_node = None
    executor = SingleThreadedExecutor()
    try:
        recorder = PointRecorder(grid, args.output, args.click_topic)
        executor.add_node(recorder)
        if args.marker_topic:
            from waypoint_markers import WaypointMarkers
            marker_node = WaypointMarkers(args.output, args.marker_topic)
            executor.add_node(marker_node)
        print("请按顺序使用 RViz 的 Publish Point 点选，完成后在本终端按 Ctrl+C。", flush=True)
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        if recorder is not None:
            print(f"共保存 {len(recorder.route['waypoints'])} 个航点。", flush=True)
    finally:
        executor.shutdown()
        if marker_node is not None:
            marker_node.destroy_node()
        if recorder is not None:
            recorder.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
