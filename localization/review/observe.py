from collections import deque
import csv
import math
import socket
import struct
import time
from pathlib import Path

import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Int32MultiArray, MultiArrayDimension
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from leg_history import (
    MAX_MATCH_DELAY_NS,
    MAX_MATCHED_ANCHOR_AGE_NS,
    LegHistory,
    LegPose,
    anchor_is_current,
    is_new_match,
    wrap,
)


LOCAL_ADDRESS = ("192.168.1.103", 43897)
MOTION_HOST = "192.168.1.120"
STATE_HEADER = (0x0901, 208, 1)
ODOM_FRAME = "nav_review_odom"
BASE_FRAME = "nav_review_base"
# LiDAR translation in the base frame, matching Lightning's measured extrinsic.
LIDAR_X, LIDAR_Z = 0.1745, 0.122
# Photo footprint plus two centimetres of padding.
FOOTPRINT = ((0.42, 0.29), (0.42, -0.29), (-0.52, -0.29), (-0.52, 0.29))


def estimate_yaw_rate(samples, stamp_ns, yaw):
    """Estimate planar angular velocity from recent motion-host yaw samples."""
    if samples:
        last_ns, last_yaw = samples[-1]
        gap_ns = stamp_ns - last_ns
        # A restart, long outage or heading reset is not a physical turn.
        if not 0 < gap_ns <= 150_000_000 or abs(wrap(yaw - last_yaw)) > math.radians(20):
            samples.clear()
    samples.append((stamp_ns, yaw))
    # Keep one sample at or just before the 100 ms window boundary.
    while len(samples) >= 2 and samples[1][0] <= stamp_ns - 100_000_000:
        samples.popleft()
    first_ns, first_yaw = samples[0]
    elapsed_ns = stamp_ns - first_ns
    if elapsed_ns < 60_000_000:
        return 0.0
    return wrap(yaw - first_yaw) / (elapsed_ns * 1e-9)


def compose(a, b):
    x, y, yaw = a
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + c * b[0] - s * b[1], y + s * b[0] + c * b[1], wrap(yaw + b[2]))


def inverse(pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (-c * x - s * y, s * x - c * y, -yaw)


def base_pose_from_lidar(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    size = math.hypot(q.x, q.y, q.z, q.w)
    if size < 1e-6 or not all(math.isfinite(v) for v in (p.x, p.y, size)):
        return None
    x, y, z, w = (q.x / size, q.y / size, q.z / size, q.w / size)
    rxx = 1 - 2 * (y*y + z*z)
    ryx = 2 * (x*y + z*w)
    rxz = 2 * (x*z + y*w)
    ryz = 2 * (y*z - x*w)
    return (p.x - LIDAR_X * rxx - LIDAR_Z * rxz,
            p.y - LIDAR_X * ryx - LIDAR_Z * ryz,
            math.atan2(ryx, rxx))


def yaw_orientation(q, yaw):
    q.z = math.sin(yaw / 2)
    q.w = math.cos(yaw / 2)


class MotionReview(Node):
    def __init__(self, listener, writer):
        super().__init__("nav_readonly_motion_review")
        self.listener = listener
        self.body_status_seq = 0
        self.last_body_status_timing = None
        self.writer = writer
        self.last_odom = None
        self.last_lidar_stamp = None
        self.start_origin = None
        self.yaw_samples = deque()
        self.odom_history = LegHistory()
        self.map_anchor = None
        self.last_marker_ns = 0
        use_map_match = self.declare_parameter("use_validated_map_pose", False).value
        pose_topic = "/lightning/map_localization" if use_map_match else "/lightning/odom"
        self.max_anchor_age_ns = MAX_MATCHED_ANCHOR_AGE_NS if use_map_match else 700_000_000
        self.max_match_delay_ns = MAX_MATCH_DELAY_NS if use_map_match else self.max_anchor_age_ns
        self.tf = TransformBroadcaster(self)
        self.map_anchor_pub = None
        if use_map_match:
            self.map_anchor_pub = self.create_publisher(
                TransformStamped, "/nav_readonly/map_anchor",
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
            self.sensor_tf = StaticTransformBroadcaster(self)
            sensor_mount = TransformStamped()
            sensor_mount.header.stamp = self.get_clock().now().to_msg()
            sensor_mount.header.frame_id = BASE_FRAME
            sensor_mount.child_frame_id = "vanjee_lidar"
            sensor_mount.transform.translation.x = LIDAR_X
            sensor_mount.transform.translation.z = LIDAR_Z
            sensor_mount.transform.rotation.w = 1.0
            self.sensor_tf.sendTransform(sensor_mount)
        self.odom_pub = self.create_publisher(Odometry, "/nav_readonly/leg_odom", 10)
        self.status_pub = self.create_publisher(
            Int32MultiArray, "/nav_readonly/body_status", 1
        )
        self.marker_pub = self.create_publisher(MarkerArray, "/nav_readonly/markers", 10)
        self.create_subscription(Odometry, pose_topic, self.on_lidar,
                                 qos_profile_sensor_data)
        self.create_timer(0.02, self.read_udp)
        self.get_logger().info(f"Listening on {LOCAL_ADDRESS}; accepting 220-byte state from {MOTION_HOST}")

    def read_udp(self):
        # Drain everything currently queued; only the latest valid robot state is used.
        latest = None
        for _ in range(512):
            try:
                packet, peer = self.listener.recvfrom(1024)
                udp_received_ns = time.monotonic_ns()
            except BlockingIOError:
                break
            if (peer[0] != MOTION_HOST or len(packet) != 220
                    or struct.unpack_from("<iii", packet) != STATE_HEADER):
                continue
            yaw = math.radians(struct.unpack_from("<d", packet, 44)[0])
            x, y = struct.unpack_from("<dd", packet, 100)
            vx, vy = struct.unpack_from("<dd", packet, 148)
            if all(math.isfinite(v) for v in (x, y, yaw, vx, vy)):
                basic, gait, policy = struct.unpack_from("<iii", packet, 12)
                motion = struct.unpack_from("<i", packet, 184)[0]
                zero_flag = packet[201]
                latest = (time.monotonic(), (x, y, wrap(yaw)), vx, vy,
                          [basic, gait, policy, motion, zero_flag], udp_received_ns)
        if latest is None:
            return
        self.last_odom = latest[:4]
        _, (x, y, yaw), vx, vy, status, udp_received_ns = latest
        msg = Odometry()
        ros_now = self.get_clock().now()
        msg.header.stamp = ros_now.to_msg()
        leg_pose = LegPose(ros_now.nanoseconds, udp_received_ns, (x, y, yaw), vx, vy)
        if self.odom_history.add(leg_pose):
            self.invalidate_map_anchor()
        msg.header.frame_id = ODOM_FRAME
        msg.child_frame_id = BASE_FRAME
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        yaw_orientation(msg.pose.pose.orientation, yaw)
        msg.twist.twist.linear.x = vx
        msg.twist.twist.linear.y = vy
        msg.twist.twist.angular.z = estimate_yaw_rate(self.yaw_samples, udp_received_ns, yaw)
        self.odom_pub.publish(msg)
        self.body_status_seq += 1
        msg_status = Int32MultiArray(data=status)
        dimension = MultiArrayDimension(size=len(status), stride=len(status))
        publish_ns = time.monotonic_ns()
        dimension.label = f"lite3_timing_v1:{self.body_status_seq}:{udp_received_ns}:{publish_ns}"
        msg_status.layout.dim = [dimension]
        self.status_pub.publish(msg_status)

        # Log producer gaps independently of the runner and bag subscribers.
        previous_timing = self.last_body_status_timing
        self.last_body_status_timing = (udp_received_ns, publish_ns)
        if previous_timing is not None:
            udp_gap_ns = udp_received_ns - previous_timing[0]
            publish_gap_ns = publish_ns - previous_timing[1]
            processing_ns = publish_ns - udp_received_ns
            if max(udp_gap_ns, publish_gap_ns) >= 250_000_000 or processing_ns >= 100_000_000:
                self.get_logger().warning(
                    f"BODY_STATUS_SOURCE seq={self.body_status_seq} udp_ns={udp_received_ns} "
                    f"publish_ns={publish_ns} udp_gap_ms={udp_gap_ns / 1e6:.1f} "
                    f"publish_gap_ms={publish_gap_ns / 1e6:.1f} "
                    f"processing_ms={processing_ns / 1e6:.1f}"
                )
        self.publish_map_state(ros_now.nanoseconds, msg.header.stamp)

    def publish_map_state(self, now_ns, stamp):
        if self.last_odom is None:
            return
        _, base_odom, _, _ = self.last_odom
        odom_to_base = self.transform(ODOM_FRAME, BASE_FRAME, base_odom, stamp)
        if not anchor_is_current(self.map_anchor, now_ns, self.max_anchor_age_ns):
            self.tf.sendTransform(odom_to_base)
            return

        _, map_to_odom = self.map_anchor
        # The transform is valid at the new leg-odom time, while the age of the
        # LiDAR fix itself stays visible separately on /nav_readonly/map_anchor.
        self.tf.sendTransform([
            self.transform("map", ODOM_FRAME, map_to_odom, stamp),
            odom_to_base,
        ])
        if now_ns - self.last_marker_ns >= 100_000_000:
            base_map = compose(map_to_odom, base_odom)
            dead_reckoning = compose(self.start_origin, base_odom)
            self.marker_pub.publish(self.markers(base_map, dead_reckoning, stamp))
            self.last_marker_ns = now_ns

    def invalidate_map_anchor(self):
        was_matched = self.map_anchor is not None
        self.map_anchor = None
        self.last_lidar_stamp = None
        self.start_origin = None
        self.yaw_samples.clear()
        if self.map_anchor_pub is not None:
            self.map_anchor_pub.publish(self.transform("map", ODOM_FRAME, (0.0, 0.0, 0.0), TimeMsg()))
        if was_matched:
            self.get_logger().warning("Motion odometry reset; map anchor invalid until a new match")

    def transform(self, parent, child, pose, stamp):
        tf = TransformStamped()
        tf.header.frame_id = parent
        tf.header.stamp = stamp
        tf.child_frame_id = child
        tf.transform.translation.x, tf.transform.translation.y, yaw = pose
        yaw_orientation(tf.transform.rotation, yaw)
        return tf

    def markers(self, base_map, dead_reckoning, stamp):
        outline = Marker()
        outline.header.frame_id = "map"
        outline.header.stamp = stamp
        outline.ns = "nav_readonly"
        outline.id = 1
        outline.type = Marker.LINE_STRIP
        outline.pose.orientation.w = 1.0
        outline.scale.x = 0.025
        outline.color.g = 0.95
        outline.color.b = 1.0
        outline.color.a = 1.0
        outline.lifetime.nanosec = 600_000_000
        for x, y in (*FOOTPRINT, FOOTPRINT[0]):
            px, py, _ = compose(base_map, (x, y, 0))
            outline.points.append(Point(x=px, y=py, z=0.07))

        nose = Marker()
        nose.header = outline.header
        nose.ns = outline.ns
        nose.id = 2
        nose.type = Marker.ARROW
        nose.pose.position = Point(x=base_map[0], y=base_map[1], z=0.09)
        yaw_orientation(nose.pose.orientation, base_map[2])
        nose.scale.x, nose.scale.y, nose.scale.z = 0.40, 0.048, 0.048
        nose.color = outline.color
        nose.lifetime = outline.lifetime

        odom_point = Marker()
        odom_point.header = outline.header
        odom_point.ns = outline.ns
        odom_point.id = 3
        odom_point.type = Marker.SPHERE
        odom_point.pose.position = Point(x=dead_reckoning[0], y=dead_reckoning[1], z=0.11)
        odom_point.pose.orientation.w = 1.0
        odom_point.scale.x = odom_point.scale.y = odom_point.scale.z = 0.085
        odom_point.color.r, odom_point.color.g, odom_point.color.b, odom_point.color.a = 1.0, 0.2, 0.7, 1.0
        odom_point.lifetime = outline.lifetime
        return MarkerArray(markers=[outline, nose, odom_point])

    def on_lidar(self, msg):
        if msg.header.frame_id != "map" or msg.child_frame_id != "lidar_link":
            return
        now = time.monotonic()
        if self.last_odom is None or now - self.last_odom[0] > 0.15:
            return
        lidar_stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        now_ns = self.get_clock().now().nanoseconds
        if not is_new_match(lidar_stamp_ns, now_ns, self.last_lidar_stamp, self.max_match_delay_ns):
            return
        base_map = base_pose_from_lidar(msg)
        if base_map is None:
            return
        odom = self.odom_history.pose_at(lidar_stamp_ns)
        if odom is None:
            self.get_logger().warning("LiDAR fix not bracketed by continuous leg odometry",
                                      throttle_duration_sec=3.0)
            return
        self.last_lidar_stamp = lidar_stamp_ns
        origin = compose(base_map, inverse(odom.pose))
        self.map_anchor = (lidar_stamp_ns, origin)
        if self.map_anchor_pub is not None:
            self.map_anchor_pub.publish(self.transform("map", ODOM_FRAME, origin, msg.header.stamp))
        if self.start_origin is None:
            self.start_origin = origin
            self.get_logger().info("Live LiDAR and robot odometry paired")
        self.writer.writerow([round(time.time(), 6), lidar_stamp_ns / 1e9, now - odom.received_ns / 1e9,
                              *base_map, *odom.pose, odom.vx, odom.vy])


def main():
    rclpy.init()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as listener, \
            Path("/review-data/samples.csv").open("x", newline="", buffering=1) as stream:
        listener.bind(LOCAL_ADDRESS)
        listener.setblocking(False)
        writer = csv.writer(stream)
        writer.writerow(["received_unix_s", "lidar_stamp_s", "odom_receive_age_s",
                         "map_x", "map_y", "map_yaw", "odom_x", "odom_y", "odom_yaw",
                         "body_vx", "body_vy"])
        node = MotionReview(listener, writer)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
