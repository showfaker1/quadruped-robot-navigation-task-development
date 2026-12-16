#!/usr/bin/env python3
"""Convert the WLR-722 point layout into FAST-LIO2's spinning lidar layout."""
from array import array
from copy import copy

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField

INPUT_FIELDS = {
    'x': (PointField.FLOAT32, 'f4'),
    'y': (PointField.FLOAT32, 'f4'),
    'z': (PointField.FLOAT32, 'f4'),
    'intensity': (PointField.FLOAT32, 'f4'),
    'ring': (PointField.UINT16, 'u2'),
    'timestamp': (PointField.FLOAT64, 'f8'),
}
OUT_DTYPE = np.dtype({'names': ['x', 'y', 'z', 'intensity', 'time', 'ring'],
                      'formats': ['<f4', '<f4', '<f4', '<f4', '<f4', '<u2'],
                      'offsets': [0, 4, 8, 12, 16, 20], 'itemsize': 22})


def convert(msg):
    """Return converted ndarray; raise ValueError for unsafe message layout."""
    if msg.width < 1 or msg.height < 1 or msg.point_step < 1:
        raise ValueError('empty cloud or invalid point_step')
    if msg.row_step < msg.width * msg.point_step:
        raise ValueError('row_step smaller than a row')
    if len(msg.data) < msg.row_step * msg.height:
        raise ValueError('truncated cloud data')
    fields = {}
    for field in msg.fields:
        if field.name in fields:
            raise ValueError('duplicate PointField: ' + field.name)
        fields[field.name] = field
    endian = '>' if msg.is_bigendian else '<'
    names, formats, offsets = [], [], []
    for name, (datatype, fmt) in INPUT_FIELDS.items():
        f = fields.get(name)
        if f is None or f.datatype != datatype or f.count != 1:
            raise ValueError('missing or incompatible field: ' + name)
        dtype = np.dtype(endian + fmt)
        if f.offset + dtype.itemsize > msg.point_step:
            raise ValueError('field outside point_step: ' + name)
        names.append(name)
        formats.append(dtype)
        offsets.append(f.offset)
    record = np.dtype({'names': names, 'formats': formats, 'offsets': offsets,
                       'itemsize': msg.point_step})
    points = np.ndarray((msg.height, msg.width), dtype=record, buffer=msg.data,
                        strides=(msg.row_step, msg.point_step)).reshape(-1)
    x, y, z = points['x'], points['y'], points['z']
    intensity, rings, timestamps = points['intensity'], points['ring'], points['timestamp']
    valid = (np.isfinite(x) & np.isfinite(y) & np.isfinite(z) & np.isfinite(intensity)
             & ((x != 0) | (y != 0) | (z != 0))
             & (rings >= 1) & (rings <= 32) & np.isfinite(timestamps)
             & (timestamps >= 0.0) & (timestamps <= 0.2))
    points = points[valid]
    if not points.size:
        raise ValueError('no valid points; inspect ring and timestamp semantics')
    points = points[np.argsort(points['timestamp'], kind='stable')]
    out = np.empty(points.size, dtype=OUT_DTYPE)
    for name in ('x', 'y', 'z', 'intensity'):
        out[name] = points[name]
    out['time'] = points['timestamp']
    out['ring'] = points['ring'] - 1
    return out


def cloud_message(source, points):
    out = PointCloud2()
    out.header = source.header
    out.height = 1
    out.width = int(points.size)
    out.is_bigendian = False
    out.is_dense = True
    for name, offset, datatype in [('x', 0, PointField.FLOAT32),
                                    ('y', 4, PointField.FLOAT32),
                                    ('z', 8, PointField.FLOAT32),
                                    ('intensity', 12, PointField.FLOAT32),
                                    ('time', 16, PointField.FLOAT32),
                                    ('ring', 20, PointField.UINT16)]:
        out.fields.append(PointField(name=name, offset=offset, datatype=datatype, count=1))
    out.point_step = OUT_DTYPE.itemsize
    out.row_step = out.width * out.point_step
    out.data = array('B', points.tobytes())
    return out


class WlrAdapter(Node):
    def __init__(self):
        super().__init__('wlr722_fastlio_adapter')
        self.declare_parameter('input_topic', '/rslidar_points')
        self.declare_parameter('output_topic', '/wlr722/fastlio_points')
        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value
        out_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.publisher = self.create_publisher(PointCloud2, output_topic, out_qos)
        in_qos = copy(qos_profile_sensor_data)
        in_qos.reliability = ReliabilityPolicy.RELIABLE
        self.subscription = self.create_subscription(PointCloud2, input_topic, self.on_cloud,
                                                     in_qos)
        self.get_logger().info(f'Converting {input_topic} to {output_topic}')
        self._last_warning_ns = 0

    def on_cloud(self, msg):
        try:
            self.publisher.publish(cloud_message(msg, convert(msg)))
        except rclpy_implementation.RCLError:
            if self.context.ok():
                raise
        except (ValueError, TypeError, BufferError) as exc:
            self._warn_throttled('cloud rejected: ' + str(exc))

    def _warn_throttled(self, text):
        now = self.get_clock().now().nanoseconds
        if not self._last_warning_ns or now - self._last_warning_ns >= 5000000000:
            self.get_logger().warning(text)
            self._last_warning_ns = now


def main():
    rclpy.init()
    node = WlrAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
