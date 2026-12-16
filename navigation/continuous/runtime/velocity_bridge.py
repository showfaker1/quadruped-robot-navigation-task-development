#!/usr/bin/env python3
"""Guarded Lite3 ROS 2 velocity transport. The default transport sends no UDP."""

import json
import math
import signal
import socket
import struct
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Int32MultiArray
from std_srvs.srv import SetBool, Trigger
from motion_feedback import ForwardResponse, TurnResponse


MOTION_HOST = ("192.168.1.120", 43893)
LOOPBACK = ("127.0.0.1", 43893)
COMMAND_TIMEOUT = 0.20
STATUS_TIMEOUT = 0.25
ODOM_TIMEOUT = 0.25
ODOM_FRAME, BASE_FRAME = "nav_review_odom", "nav_review_base"
IDLE_TIMEOUT = 3.0
STATIONARY_LEASE = 0.75
STATIONARY_MAX_DURATION = 6.5
MAX_FORWARD = 0.10
MAX_YAW = 0.25
ZERO = (0.0, 0.0, 0.0)
HEARTBEAT = struct.pack("<III", 0x21040001, 0, 0)
NAVIGATION_MODE = struct.pack("<III", 0x21010C03, 0, 0)
MANUAL_MODE = struct.pack("<III", 0x21010C02, 0, 0)


def command_velocity(message):
    x, y, yaw = message.linear.x, message.linear.y, message.angular.z
    unused = (message.linear.z, message.angular.x, message.angular.y)
    if not all(math.isfinite(value) for value in (x, y, yaw, *unused)):
        raise ValueError("velocity contains a non-finite value")
    if any(unused):
        raise ValueError("velocity requests an unsupported axis")
    return (max(0.0, min(MAX_FORWARD, x)), 0.0, max(-MAX_YAW, min(MAX_YAW, yaw)))


class VelocityBridge(Node):
    def __init__(self):
        super().__init__("lite3_velocity_bridge")
        read_only = ParameterDescriptor(read_only=True)
        mode = self.declare_parameter("transport_mode", "disabled", read_only).value
        self.mode_verified = self.declare_parameter(
            "operator_verified_navigation_mode", False, read_only
        ).value
        self.mode_switch_authorized = self.declare_parameter(
            "operator_authorized_mode_switch", False, read_only
        ).value
        if self.mode_verified and self.mode_switch_authorized:
            raise ValueError("choose either operator-verified mode or an authorized mode switch")
        if mode not in ("disabled", "loopback", "hardware"):
            raise ValueError("transport_mode must be disabled, loopback or hardware")
        self.mode = mode
        self.destination = MOTION_HOST if mode == "hardware" else LOOPBACK
        self.socket = None
        if self.mode != "disabled":
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.socket.setblocking(False)

        self.armed_at = None
        self.last_command = None
        self.idle_since = None
        self.hold_started = None
        self.hold_until = None
        self.ready_status_at = None
        self.body_status = None
        self.latest_leg_pose = None
        self.latest_leg_stamp = 0
        self.latest_leg_at = None
        self.forward_response = ForwardResponse(COMMAND_TIMEOUT)
        self.turn_response = TurnResponse(COMMAND_TIMEOUT)
        self.motion_response_fault = False
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Int32MultiArray, "/nav_readonly/body_status", self.on_status, qos)
        self.create_subscription(Twist, "/lite3_nav/limited_cmd", self.on_velocity, qos)
        self.create_subscription(Odometry, "/nav_readonly/leg_odom", self.on_leg_odom, qos)
        self.create_service(Trigger, "/lite3_nav/arm_velocity", self.arm)
        self.create_service(Trigger, "/lite3_nav/disarm_velocity", self.disarm)
        self.create_service(SetBool, "/lite3_nav/stationary_hold", self.stationary_hold)
        armed_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.armed_pub = self.create_publisher(Bool, "/lite3_nav/velocity_armed", armed_qos)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.02, self.watchdog, clock=self.steady_clock)
        self.create_timer(0.10, self.publish_armed, clock=self.steady_clock)
        self.create_timer(0.20, self.heartbeat, clock=self.steady_clock)
        self.publish_armed()
        self.get_logger().info(f"Velocity transport {mode}; awaiting explicit arm")

    def on_status(self, message):
        self.watchdog()
        values = tuple(message.data)
        changed = values != self.body_status
        self.body_status = values
        # Expected motion states are standing (0) and ordinary gait stepping (1).
        if len(values) == 5 and values[0] == 6 and values[3] in (0, 1) and values[4] in (0, 1):
            self.ready_status_at = time.monotonic()
            if changed and self.armed_at is not None:
                self.log_feedback("body_status_changed")
        else:
            self.ready_status_at = None
            self.stop_and_disarm("motion host reported an ineligible body state")

    def on_leg_odom(self, message):
        if message.header.frame_id != ODOM_FRAME or message.child_frame_id != BASE_FRAME:
            return
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        if stamp <= self.latest_leg_stamp or not -0.1 <= age <= ODOM_TIMEOUT:
            return
        p = message.pose.pose.position
        q = message.pose.pose.orientation
        if not all(math.isfinite(value) for value in (p.x, p.y, q.x, q.y, q.z, q.w)):
            return
        if not math.isclose(math.hypot(q.x, q.y, q.z, q.w), 1.0, abs_tol=0.01):
            return
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.latest_leg_pose = (p.x, p.y, yaw)
        self.latest_leg_stamp = stamp
        self.latest_leg_at = time.monotonic()

    def leg_odom_ready(self, now):
        if self.latest_leg_at is None:
            return False
        source_age = (self.get_clock().now().nanoseconds - self.latest_leg_stamp) * 1e-9
        return now - self.latest_leg_at <= ODOM_TIMEOUT and -0.1 <= source_age <= ODOM_TIMEOUT

    def log_feedback(self, event, **fields):
        states = ("basic", "gait", "policy", "motion_action", "zero_position")
        status = dict(zip(states, self.body_status or ()))
        payload = {
            "event": event,
            "monotonic_ns": time.monotonic_ns(),
            "ros_time_ns": self.get_clock().now().nanoseconds,
            "body_status": status,
            "leg_odom_stamp_ns": self.latest_leg_stamp,
            **fields,
        }
        self.get_logger().info("MOTION_FEEDBACK " + json.dumps(payload, separators=(",", ":")))

    def publish_armed(self):
        self.armed_pub.publish(Bool(data=self.armed_at is not None))

    def status_ready(self, now):
        return self.ready_status_at is not None and now - self.ready_status_at <= STATUS_TIMEOUT

    def arm(self, _request, response):
        self.watchdog()
        now = time.monotonic()
        if self.mode == "disabled":
            response.message = "UDP transport is disabled"
        elif self.mode == "hardware" and not (self.mode_verified or self.mode_switch_authorized):
            response.message = "operator has not confirmed navigation mode or authorized a mode switch"
        elif self.motion_response_fault:
            response.message = "previous motion command lacked feedback; start a new supervised run after inspection"
        elif not self.status_ready(now):
            response.message = "no fresh eligible body status"
        elif self.mode == "hardware" and not self.leg_odom_ready(now):
            response.message = "no fresh leg odometry"
        else:
            if self.armed_at is None:
                self.armed_at = now
                self.last_command = None
                self.idle_since = now
                if not self.prepare_motion():
                    self.stop_and_disarm("arm datagram failed")
                    response.message = "arm datagram failed; velocity disarmed"
                    return response
                self.publish_armed()
                self.get_logger().info("Velocity armed")
                self.log_feedback(
                    "armed",
                    navigation_mode_datagram_sent=self.mode_switch_authorized,
                    operator_verified_mode=self.mode_verified,
                    motion_host_ack=None,
                )
            response.success = True
            if self.mode_switch_authorized:
                response.message = "velocity armed; navigation-mode datagram sent without acknowledgment"
            else:
                response.message = "velocity armed"
        return response

    def prepare_motion(self):
        if not self.mode_switch_authorized:
            return self.send_datagram(HEARTBEAT)
        return (
            self.send_velocity(ZERO)
            and self.send_datagram(HEARTBEAT)
            and self.send_datagram(NAVIGATION_MODE)
            and self.send_velocity(ZERO)
        )

    def disarm(self, _request, response):
        was_armed = self.armed_at is not None
        response.success = self.stop_and_disarm("operator disarmed velocity")
        if not was_armed:
            response.message = "velocity was already disarmed"
        elif response.success:
            response.message = "velocity disarmed; zero datagrams sent without acknowledgment"
            if self.mode_switch_authorized:
                response.message = "velocity disarmed; zero and manual-mode datagrams sent without acknowledgment"
        else:
            response.message = "velocity disarmed; one or more stop datagrams failed"
        return response

    def stationary_hold(self, request, response):
        # This service can only restrict an existing authorization. It never arms.
        self.watchdog()
        now = time.monotonic()
        if self.armed_at is None:
            response.message = "velocity is disarmed"
            return response
        if self.idle_since is None or (self.mode == "hardware" and not self.leg_odom_ready(now)):
            self.stop_and_disarm("stationary hold requested without a healthy stopped command")
            response.message = "stationary hold unavailable"
            return response
        if request.data:
            if self.hold_started is None:
                if not self.send_velocity(ZERO):
                    self.stop_and_disarm("failed to establish zero output for stationary hold")
                    response.message = "failed to establish zero output"
                    return response
                self.hold_started = now
            self.hold_until = min(now + STATIONARY_LEASE, self.hold_started + STATIONARY_MAX_DURATION)
        elif self.hold_started is not None:
            self.hold_started = self.hold_until = None
            self.idle_since = now
        else:
            response.message = "no active stationary hold to release"
            return response
        response.success = True
        return response

    def send_datagram(self, packet):
        try:
            sent = self.socket.sendto(packet, self.destination)
            if sent != len(packet):
                raise OSError(f"short UDP send: {sent} of {len(packet)} bytes")
        except OSError as error:
            message = f"Motion UDP send failed: {error}"
            if self.context.ok():
                self.get_logger().error(message)
            else:
                print(message, file=sys.stderr)
            return False
        return True

    def send_velocity(self, velocity):
        x, y, yaw = velocity
        ok = True
        # Lite3 ROS convention matches the vendor bridge, including the yaw sign.
        for code, value in ((0x0140, x), (0x0145, y), (0x0141, -yaw)):
            if not self.send_datagram(struct.pack("<IIId", code, 8, 1, value)):
                ok = False
        return ok

    def heartbeat(self):
        self.watchdog()
        if self.armed_at is not None and not self.send_datagram(HEARTBEAT):
            self.stop_and_disarm("heartbeat failed")

    def stop_and_disarm(self, reason, **feedback):
        if self.armed_at is None:
            return True
        self.armed_at = None
        self.last_command = None
        self.idle_since = None
        self.hold_started = self.hold_until = None
        self.forward_response.reset()
        self.turn_response.reset()
        stopped = self.send_velocity(ZERO)
        if self.mode_switch_authorized:
            stopped = self.send_datagram(MANUAL_MODE) and stopped
        if self.context.ok():
            self.publish_armed()
            self.log_feedback("disarmed", reason=reason, stop_datagrams_sent=stopped, **feedback)
            self.get_logger().warn(f"Velocity disarmed: {reason}")
        return stopped

    def watchdog(self):
        if self.armed_at is None:
            return
        now = time.monotonic()
        if not self.status_ready(now):
            self.stop_and_disarm("body status stopped updating")
        elif self.hold_until is not None:
            if now >= self.hold_until or (self.mode == "hardware" and not self.leg_odom_ready(now)):
                self.stop_and_disarm("stationary hold expired or leg odometry stopped updating")
        elif self.idle_since is not None:
            if now - self.idle_since >= IDLE_TIMEOUT:
                self.stop_and_disarm("zero-velocity window expired")
        elif now - self.last_command >= COMMAND_TIMEOUT:
            self.stop_and_disarm("active velocity command timed out")
        elif self.mode == "hardware" and not self.leg_odom_ready(now):
            self.stop_and_disarm("leg odometry stopped updating")

    def on_velocity(self, message):
        # Check elapsed time before accepting a new message even if the timer
        # callback was delayed by the executor.
        self.watchdog()
        if self.armed_at is None:
            return
        try:
            velocity = command_velocity(message)
        except ValueError as error:
            self.stop_and_disarm(str(error))
            return
        if self.hold_until is not None and any((message.linear.x, message.linear.y, message.angular.z)):
            self.stop_and_disarm("nonzero command arrived during stationary hold")
            return
        if self.mode == "hardware" and velocity != ZERO and not self.leg_odom_ready(time.monotonic()):
            self.stop_and_disarm("no fresh leg odometry for nonzero velocity")
            return
        if not self.send_velocity(velocity):
            self.stop_and_disarm("velocity transport failed")
            return
        self.last_command = time.monotonic()
        if velocity != ZERO:
            self.idle_since = None
        elif self.idle_since is None:
            self.idle_since = self.last_command
        if self.mode == "hardware":
            forward = self.forward_response.sent(self.last_command, velocity[0], self.latest_leg_pose)
            turn = self.turn_response.sent(
                self.last_command, velocity[0], velocity[2], self.latest_leg_pose[2]
            )
            if forward is not None:
                self.check_motion_feedback(
                    "forward_response", "forward UDP sent locally without measured chassis motion", forward
                )
            elif turn is not None:
                self.check_motion_feedback(
                    "turn_response", "turn UDP sent locally without measured same-direction yaw", turn
                )

    def check_motion_feedback(self, event, stop_reason, feedback):
        if feedback["motion_observed"]:
            self.log_feedback(event, **feedback)
        else:
            self.motion_response_fault = True
            self.stop_and_disarm(stop_reason, **feedback)

    def close(self):
        try:
            self.stop_and_disarm("bridge shutdown")
        finally:
            if self.socket is not None:
                self.socket.close()


def main():
    stopping = False

    def request_shutdown(_signum, _frame):
        nonlocal stopping
        stopping = True

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)
    executor = SingleThreadedExecutor()
    bridge = None
    try:
        bridge = VelocityBridge()
        executor.add_node(bridge)
        while not stopping and rclpy.ok():
            executor.spin_once(timeout_sec=0.05)
    finally:
        if bridge is not None:
            bridge.close()
            executor.remove_node(bridge)
            bridge.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
