"""Brief, read-only ROS 2 telemetry in the running motion-review container."""

import json
import re
import subprocess


# Passed on stdin, so the review container needs no project mount or install.
_SCRIPT = r"""
import json
import os
import time
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import Int32MultiArray
from tf2_msgs.msg import TFMessage
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy


streams = {
    '/rslidar_points': ('原始雷达', PointCloud2),
    '/wlr722/fastlio_points': ('适配点云', PointCloud2),
    '/vanjee_lidar_imu_packets': ('IMU', Imu),
    '/lightning/odom': ('激光里程计', Odometry),
    '/lightning/map_localization': ('雷达定位', Odometry),
    '/lightning/map_localization_scan': ('匹配点云', PointCloud2),
    '/nav_readonly/leg_odom': ('腿部里程计', Odometry),
    '/nav_readonly/map_anchor': ('地图修正', TransformStamped),
    '/nav_readonly/body_status': ('底盘状态', Int32MultiArray),
    '/tf': ('动态 TF', TFMessage),
    '/tf_static': ('静态 TF', TFMessage),
    '/lite3_nav/obstacle_cloud': ('局部避障', PointCloud2),
    '/lite3_nav/global_obstacles': ('全局避障', PointCloud2),
}
links = {
    ('map', 'nav_review_odom'): 'map → nav_review_odom',
    ('nav_review_odom', 'nav_review_base'): 'nav_review_odom → nav_review_base',
    ('nav_review_base', 'vanjee_lidar'): 'nav_review_base → vanjee_lidar',
}


class Sample:
    def __init__(self):
        self.count = 0
        self.detail = ''
        self.max_gap = 0.

    def add(self, now):
        if self.count:
            self.max_gap = max(self.max_gap, now - self.last)
        else:
            self.first = now
        self.count += 1
        self.last = now

    def report(self, now):
        if not self.count:
            return '窗口内未收到'
        text = f'{self.count} 次'
        if self.count > 1 and self.last > self.first:
            hz = (self.count - 1) / (self.last - self.first)
            text += f'，{hz:.1f} Hz，最大间隔 {self.max_gap:.3f} s'
        return text + f'，末次接收距采样结束 {now-self.last:.3f} s' + self.detail


samples = {k: Sample() for k in (*streams, *links)}


def callback(topic):
    sample = samples[topic]

    def receive(msg):
        now = time.monotonic()
        sample.add(now)
        if isinstance(msg, TFMessage):
            for tf in msg.transforms:
                pair = (tf.header.frame_id.lstrip('/'), tf.child_frame_id.lstrip('/'))
                if pair in links:
                    samples[pair].add(now)
        elif isinstance(msg, Int32MultiArray):
            keys = ('basic', 'gait', 'policy', 'motion_action', 'zero_position')
            sample.detail = '，' + ' '.join(f'{k}={v}' for k, v in zip(keys, msg.data))
            if len(msg.data) != len(keys):
                sample.detail += f'（字段数 {len(msg.data)}）'
        elif isinstance(msg, PointCloud2):
            sample.detail = f'，末帧 {msg.width * msg.height} 点'
        if hasattr(msg, 'header'):
            stamp = msg.header.stamp
            sample.detail += f'，{msg.header.frame_id} t={stamp.sec}.{stamp.nanosec:09d}'

    return receive


def collect(node):
    # A volatile reader counts only newly received data. Static transforms
    # may be published once, long before the observer is started.
    static = QoSProfile(depth=16, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for topic, (_, cls) in streams.items():
        qos = static if topic == '/tf_static' else qos_profile_sensor_data
        node.create_subscription(cls, topic, callback(topic), qos)
    start = time.monotonic()
    while time.monotonic() - start < 2.5:
        rclpy.spin_once(node, timeout_sec=0.04)
    end = time.monotonic()
    report = {'本机观察': f'域 191，采样 {end-start:.2f} s，仅统计接收，不作导航判定'}
    for topic, (label, cls) in streams.items():
        expected = cls.__module__.split('.')[0] + '/msg/' + cls.__name__
        publishers = node.get_publishers_info_by_topic(topic)
        seen = {p.topic_type for p in publishers}
        text = samples[topic].report(end)
        if seen and seen != {expected}:
            text += '，发布类型 ' + ', '.join(sorted(seen)) + '，预期 ' + expected
        elif not publishers:
            text += '，采样结束时未发现发布者'
        report[f'{label} {topic}'] = text
    for pair, label in links.items():
        report[label] = samples[pair].report(end)
    return report


rclpy.init(args=['--ros-args', '--disable-external-lib-logs'])
node = rclpy.create_node('l3_probe_' + str(os.getpid()), enable_rosout=False,
                         start_parameter_services=False)
try:
    print('L3_PROBE=' + json.dumps(collect(node)), flush=True)
finally:
    node.destroy_node()
    rclpy.shutdown()
"""


def probe(container_id: str) -> dict[str, str]:
    """Sample the selected review container. No control output or motion checks."""
    if not isinstance(container_id, str) or not re.fullmatch(r"[a-f0-9]{64}", container_id):
        raise RuntimeError("实时自检需要 wlr722-motion-review 的完整容器 ID")
    args = [
        "docker",
        "exec",
        "-i",
        "-e",
        "ROS_DOMAIN_ID=191",
        "-e",
        "ROS_LOCALHOST_ONLY=1",
        container_id,
        "bash",
        "-ec",
        "source /opt/ros/humble/setup.bash; exec timeout -k 0.3s 5s python3 -B -",
    ]
    try:
        result = subprocess.run(
            args,
            input=_SCRIPT,
            encoding="utf-8",
            errors="replace",
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=6,
        )
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError("实时自检超过 6 秒，无法得到完整采样") from exc
    except OSError as exc:
        raise RuntimeError(f"无法启动实时自检，{exc}") from exc
    if result.returncode in (124, 137):
        raise RuntimeError("容器内实时自检超时，未取得完整采样")
    if result.returncode:
        reason = (result.stderr.strip() or result.stdout.strip())[-480:]
        raise RuntimeError(f"实时自检退出码 {result.returncode}，{reason}")
    lines = [line[9:] for line in result.stdout.splitlines() if line.startswith("L3_PROBE=")]
    try:
        report = json.loads(lines[-1])
    except (IndexError, ValueError) as exc:
        raise RuntimeError("实时自检未返回可解析的采样报告") from exc
    if (
        not isinstance(report, dict)
        or not report
        or not all(isinstance(k, str) and isinstance(v, str) for k, v in report.items())
    ):
        raise RuntimeError("实时自检报告格式异常")
    return report
