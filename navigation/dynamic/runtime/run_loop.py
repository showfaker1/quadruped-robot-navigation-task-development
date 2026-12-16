"""Send the saved loop as ordered Nav2 goals, with an explicit hardware gate."""
import argparse
import hashlib
import json
import math
import os
from collections import deque
from pathlib import Path
import signal
import sys
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from lifecycle_msgs.srv import GetState
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path as NavPath
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Int32MultiArray
from std_srvs.srv import SetBool, Trigger
from rosbag2_interfaces.srv import Snapshot
from tf2_ros import Buffer, TransformException, TransformListener
from terminal_turn_guard import TerminalTurnGuard
from waypoint_handoff import (
    APPROACH as TURN_MARGIN_XY, POSITION_LIMIT as WAYPOINT_SETTLE_XY,
    YAW_LIMIT as SETTLE_YAW_MAX, LOOKAHEAD, CONTROL_YAW, check_yaw, path_heading,
)


SCOPE = "/lite3_nav"
BASE = "nav_review_base"
ODOM = "nav_review_odom"
TURN_POSITION_LIMIT = 0.20
FIRST_FORWARD_DISTANCE = 0.12
WAYPOINT_SETTLE_PERIOD = 0.30
LIVE_STANDSTILL_TIMEOUT = 2.25
TURN_READY_TIMEOUT = 6.0
TURN_FIX_MAX_AGE_NS = 700_000_000
TURN_STANDSTILL_XY = 0.01
TURN_STANDSTILL_YAW = math.radians(2.0)
TURN_POSE_CONSISTENCY_YAW = 0.02
STATIONARY_REBASE_MAX_XY = 0.05
STATIONARY_REBASE_MAX_YAW = math.radians(5.0)
APPROACH_CORRECTION_XY = 0.02
MAP_ANCHOR_MAX_AGE_NS = 3_500_000_000


def angle(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def can_review_in_place(pose, target):
    return math.dist(pose[:2], target[:2]) <= TURN_MARGIN_XY


def resume_forward_requirement(distance, xy_tolerance):
    # A position goal at startup or resume can be only a few centimeters outside the
    # arrival circle. Keep a measurable motion floor for any velocity sent.
    return min(FIRST_FORWARD_DISTANCE, max(0.03, 0.60 * (distance - xy_tolerance)))


def standstill_command_ready(age, linear, angular, idle):
    return abs(linear) <= 0.008 and abs(angular) <= 0.025 and (age < 0.20 or idle)


def distance_to_leg(pose, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_sq = dx * dx + dy * dy
    if length_sq == 0:
        return math.dist(pose[:2], start[:2])
    offset_x, offset_y = pose[0] - start[0], pose[1] - start[1]
    along = min(1.0, max(0.0, (offset_x * dx + offset_y * dy) / length_sq))
    return math.hypot(offset_x - along * dx, offset_y - along * dy)


def near_resume_leg(pose, previous, target):
    if distance_to_leg(pose, previous, target) <= 0.30:
        return True
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    return math.hypot(dx, dy) <= 0.40 and abs(angle(math.atan2(dy, dx), pose[2])) <= math.radians(40)


def pose_changed(pose, reference, xy_limit, yaw_limit):
    return (math.dist(pose[:2], reference[:2]) > xy_limit
            or abs(angle(pose[2], reference[2])) > yaw_limit)


def apply_odom_delta(map_pose, initial_odom, odom):
    """Project current odometry into the map using the earlier map-to-odom transform."""
    yaw = map_pose[2] - initial_odom[2]
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = odom[0] - initial_odom[0], odom[1] - initial_odom[1]
    return map_pose[0] + c*dx - s*dy, map_pose[1] + s*dx + c*dy, odom[2] + yaw


def body_reference_correction(previous_anchor, current_anchor, body_xy):
    """Compare two map-to-odom transforms at the same chassis position."""
    body = (*body_xy, 0.0)
    before = apply_odom_delta(previous_anchor, (0.0, 0.0, 0.0), body)
    after = apply_odom_delta(current_anchor, (0.0, 0.0, 0.0), body)
    return math.dist(before[:2], after[:2]), abs(angle(after[2], before[2]))


def read_route(path, map_dir):
    route = json.loads(path.read_text())
    hashes = {name: hashlib.sha256((map_dir / name).read_bytes()).hexdigest()
              for name in ("map.yaml", "map.pgm")}
    if route["frame_id"] != "map" or route["map_sha256"] != hashes:
        raise ValueError("路线与运行地图的坐标系或校验值不一致")
    points = route["waypoints"]
    initial = tuple(route["start"][key] for key in ("x", "y", "yaw"))
    if not points or points[-1]["id"] != "return_to_start":
        raise ValueError("回环缺少返回起点目标")
    if tuple(points[-1][key] for key in ("x", "y", "yaw")) != initial:
        raise ValueError("回环终点与起点的位置或朝向不同")

    goals = []
    for index, point in enumerate(points):
        x, y = point["x"], point["y"]
        # NavFn needs only x,y. Only the final goal has an absolute yaw.
        yaw = point["yaw"] if index == len(points) - 1 else 0.0
        if goals and math.dist((x, y), goals[-1][1][:2]) <= TURN_MARGIN_XY:
            raise ValueError("相邻航点间距未超过进点半径，请检查路线")
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            raise ValueError("航点包含无效坐标")
        goals.append((point["id"], (x, y, yaw)))
    return initial, goals


class RouteRunner(Node):
    def __init__(self, mode, resume_at=None):
        super().__init__("lite3_route_runner")
        self.route_executor = SingleThreadedExecutor()
        self.route_executor.add_node(self)
        self.mode = mode
        self.resume_at = resume_at
        self.watch_first_forward = False
        self.received = {}
        self.last_rejected = {}
        self.body = None
        self.body_status_timing = deque(maxlen=16)
        self.armed = False
        self.arm_called = False
        self.active_goal = None
        self.last_anchor = None
        self.anchor_capture_ns = None
        self.anchor_pose = None
        self.anchor_sequence = 0
        self.turn_evidence = None
        self.turn_command = (0.0, 0.0)
        self.linear_command = 0.0
        self.turn_start = None
        self.confirmed_turn_signs = set()
        self.first_step = None
        self.first_step_required = FIRST_FORWARD_DISTANCE

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.planner = ActionClient(self, ComputePathToPose, SCOPE + "/compute_path_to_pose")
        self.navigator = ActionClient(self, NavigateToPose, SCOPE + "/navigate_to_pose")
        self.align_controller = ActionClient(self, FollowPath, SCOPE + "/follow_path")
        self.arm = self.create_client(Trigger, SCOPE + "/arm_velocity")
        self.disarm = self.create_client(Trigger, SCOPE + "/disarm_velocity")
        self.hold_service = self.create_client(SetBool, SCOPE + "/stationary_hold")
        self.hold_renew_at = None
        self.lifecycle = {
            node: self.create_client(GetState, SCOPE + f"/{node}/get_state")
            for node in ("planner_server", "controller_server", "bt_navigator", "velocity_smoother")
        }
        self.controller_params = self.create_client(
            GetParameters, SCOPE + "/controller_server/get_parameters"
        )
        anchor_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TransformStamped, "/nav_readonly/map_anchor", self.on_map_anchor, anchor_qos)
        self.create_subscription(Int32MultiArray, "/nav_readonly/body_status", self.on_body, 1)
        self.create_subscription(PointCloud2, SCOPE + "/obstacle_cloud", self.on_cloud, 5)
        self.create_subscription(PointCloud2, SCOPE + "/global_obstacles", self.on_global_cloud, 2)
        self.create_subscription(OccupancyGrid, SCOPE + "/local_costmap/costmap", self.on_costmap, 5)
        self.create_subscription(Bool, SCOPE + "/velocity_armed", self.on_armed, 5)
        self.create_subscription(Twist, SCOPE + "/limited_cmd", self.on_velocity, 5)

    def reject_input(self, stream, reason):
        self.last_rejected[stream] = (time.monotonic(), reason)

    def accept_input(self, stream):
        self.received[stream] = time.monotonic()
        self.last_rejected.pop(stream, None)

    def observe_stamped(self, stream, header, expected_frame, stamp_limit, empty=False):
        if header.frame_id != expected_frame:
            self.reject_input(stream, f"坐标系 {header.frame_id!r}，预期 {expected_frame!r}")
        elif empty:
            self.reject_input(stream, "收到空数据")
        else:
            stamp = Time.from_msg(header.stamp)
            age = (self.get_clock().now().nanoseconds - stamp.nanoseconds) * 1e-9
            if -0.1 <= age <= stamp_limit:
                self.accept_input(stream)
            else:
                self.reject_input(stream, f"采集时间差 {age:.3f}s，允许 [-0.100, {stamp_limit:.3f}]s")

    def on_cloud(self, msg):
        self.observe_stamped("雷达避障", msg.header, "vanjee_lidar", 0.50, empty=msg.width * msg.height <= 0)

    def on_global_cloud(self, msg):
        self.observe_stamped("全局避障点云", msg.header, "vanjee_lidar", 0.50, empty=msg.width * msg.height <= 0)

    def on_costmap(self, msg):
        self.observe_stamped("局部代价地图", msg.header, ODOM, 1.0, empty=not (msg.info.width and msg.info.height))

    def on_body(self, msg):
        if len(msg.data) == 5:
            self.accept_input("运动主机")
            self.body = tuple(msg.data)
            callback_ns = time.monotonic_ns()
            dimensions = getattr(getattr(msg, "layout", None), "dim", ())
            if not dimensions:
                return
            label = dimensions[0].label
            marker, _, values = label.partition(":")
            if marker != "lite3_timing_v1":
                return
            try:
                seq, udp_ns, publish_ns = map(int, values.split(":"))
            except ValueError:
                return
            if seq > 0 and 0 < udp_ns <= publish_ns <= callback_ns:
                self.body_status_timing.append((seq, udp_ns, publish_ns, callback_ns))
        else:
            self.reject_input("运动主机", f"状态字段数 {len(msg.data)}，预期 5")

    def report_body_status_timing(self, stopped_ns, samples):
        try:
            print(
                f"BODY_STATUS_RUNNER stopped_ns={stopped_ns} "
                f"(seq, udp_ns, publish_ns, callback_ns)={list(samples)}",
                file=sys.stderr, flush=True,
            )
        except OSError:
            pass

    def on_map_anchor(self, msg):
        if msg.header.frame_id != "map" or msg.child_frame_id != ODOM:
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp == 0:
            self.anchor_sequence += 1
            self.anchor_capture_ns = None
            self.anchor_pose = None
            return
        age = self.get_clock().now().nanoseconds - stamp
        p, q = msg.transform.translation, msg.transform.rotation
        if (not -100_000_000 <= age <= MAP_ANCHOR_MAX_AGE_NS
                or (self.anchor_capture_ns is not None and stamp < self.anchor_capture_ns)
                or not all(math.isfinite(v) for v in (p.x, p.y, q.z, q.w))):
            # Invalidate turn evidence while retaining the accepted timestamp watermark.
            self.anchor_sequence += 1
            self.anchor_pose = None
            return
        if stamp == self.anchor_capture_ns:
            return
        self.anchor_pose = (p.x, p.y, 2 * math.atan2(q.z, q.w))
        self.anchor_capture_ns = stamp
        self.anchor_sequence += 1

    def verify_map_anchor(self):
        if self.anchor_capture_ns is None or self.anchor_pose is None:
            raise RuntimeError("尚无与腿部里程计配对的有效地图定位")
        age = self.get_clock().now().nanoseconds - self.anchor_capture_ns
        if not -100_000_000 <= age <= MAP_ANCHOR_MAX_AGE_NS:
            raise RuntimeError(f"地图定位源数据已过期或时间无效（距采集 {age / 1e9:.3f}s）")

    def on_armed(self, msg):
        self.received["速度桥"] = time.monotonic()
        self.armed = msg.data

    def begin_first_step(self, raw_start, direction):
        self.first_step = (time.monotonic(), raw_start, direction)
        self.first_step_velocity_samples = 0
        self.first_step_forward_commands = 0
        self.first_step_peak_vx = 0.0

    def on_velocity(self, msg):
        self.turn_command = time.monotonic(), msg.angular.z
        self.linear_command = math.hypot(msg.linear.x, msg.linear.y)
        if self.watch_first_forward and msg.linear.x > 0.02:
            raw_start = self.lookup(ODOM, BASE)
            self.begin_first_step(raw_start, raw_start[2])
            self.watch_first_forward = False
        if self.first_step is not None:
            self.first_step_velocity_samples += 1
            if msg.linear.x > 0.02:
                self.first_step_forward_commands += 1
            self.first_step_peak_vx = max(self.first_step_peak_vx, msg.linear.x)

    def verify_turn_direction(self):
        updated, angular = self.turn_command
        now = time.monotonic()
        if now - updated > 0.20 or not math.isfinite(angular) or abs(angular) < 0.10:
            self.turn_start = None
            return
        sign = math.copysign(1.0, angular)
        yaw = self.lookup(ODOM, BASE)[2]
        if self.turn_start is None or self.turn_start[0] != sign:
            self.turn_start = (sign, now, yaw)
            return
        _, started, initial = self.turn_start
        turn = sign * angle(yaw, initial)
        if now - started >= 0.65 and turn < -0.07:
            raise RuntimeError("底盘转向与 Nav2 角速度指令方向相反")
        if turn > 0.10 and sign not in self.confirmed_turn_signs:
            self.confirmed_turn_signs.add(sign)
            print(f"已核对实机{'左' if sign > 0 else '右'}转与控制指令同向。", flush=True)

    def require_fresh(self, stream, seconds):
        now = time.monotonic()
        accepted = self.received.get(stream)
        if accepted is not None and now - accepted <= seconds:
            return
        detail = "尚未收到有效数据" if accepted is None else f"距上次有效回调 {now - accepted:.3f}s"
        rejected = self.last_rejected.get(stream)
        if rejected is not None:
            when, reason = rejected
            detail += f"，最近一次回调在 {now - when:.3f}s 前被拒绝，{reason}"
        elif accepted is None:
            detail += "，尚无回调"
        raise RuntimeError(f"{stream}没有新数据（{detail}，有效回调间隔上限 {seconds:.3f}s）")

    def lookup(self, parent, child):
        return self.lookup_stamped(parent, child)[0]

    def lookup_stamped(self, parent, child):
        try:
            transform = self.tf.lookup_transform(parent, child, Time())
        except TransformException as exc:
            raise RuntimeError(f"缺少 {parent} → {child} 位姿") from exc
        stamp = Time.from_msg(transform.header.stamp)
        age = (self.get_clock().now().nanoseconds - stamp.nanoseconds) * 1e-9
        if not -0.1 <= age <= 0.35:
            reason = "位姿已过期" if age > 0.35 else "位姿时间超前"
            raise RuntimeError(f"{parent} → {child} {reason}（时间差 {age:.3f}s，允许 [-0.100, 0.350]s）")
        p = transform.transform.translation
        q = transform.transform.rotation
        if not all(math.isfinite(v) for v in (p.x, p.y, q.z, q.w)):
            raise RuntimeError("TF 位姿无效")
        return (p.x, p.y, 2 * math.atan2(q.z, q.w)), stamp.nanoseconds

    def lookup_waypoint_pose(self):
        pose, stamp = self.lookup_stamped("map", BASE)
        try:
            relative = self.tf.lookup_transform(ODOM, BASE, Time(nanoseconds=stamp)).transform
        except TransformException as exc:
            raise RuntimeError("地图位姿缺少同一时刻的腿部里程计") from exc
        p, q = relative.translation, relative.rotation
        if not all(math.isfinite(v) for v in (p.x, p.y, q.z, q.w)):
            raise RuntimeError("同步里程计无效")
        return pose, (p.x, p.y, 2 * math.atan2(q.z, q.w)), stamp

    def map_fix_matches(self, pose, odom):
        if self.anchor_pose is None:
            return False
        mapped = apply_odom_delta(self.anchor_pose, (0.0, 0.0, 0.0), odom)
        # The fix and TF arrive on separate subscriptions. Wait for their matching pair.
        return not pose_changed(mapped, pose, 0.005, 0.005)

    def verify_inputs(self, require_arm=False):
        if self.mode == "simulate":
            return
        self.verify_map_anchor()
        limits = {"雷达避障": 0.50, "全局避障点云": 0.50, "局部代价地图": 2.0, "运动主机": 0.20}
        for stream, age in limits.items():
            self.require_fresh(stream, age)
        if require_arm:
            self.require_fresh("速度桥", 0.4)
            if not self.armed:
                raise RuntimeError("速度桥已退出授权")
            if self.body[0] != 6:
                raise RuntimeError(f"底盘退出力控状态（{self.body[0]}）")
            anchor, stamp = self.lookup_stamped("map", ODOM)
            if not all(math.isfinite(value) for value in anchor):
                raise RuntimeError("地图锚点包含无效数值")
            if self.last_anchor is not None and anchor != self.last_anchor:
                try:
                    translation = self.tf.lookup_transform(ODOM, BASE, Time(nanoseconds=stamp)).transform.translation
                except TransformException as exc:
                    raise RuntimeError("定位跳变检查缺少同一时刻的腿部里程计") from exc
                body_xy = (translation.x, translation.y)
                if not all(math.isfinite(value) for value in body_xy):
                    raise RuntimeError("定位跳变检查收到无效的腿部里程计位置")
                shift, rotation = body_reference_correction(self.last_anchor, anchor, body_xy)
                if shift > 0.18 or rotation > math.radians(12):
                    raise RuntimeError(f"地图定位发生跳变（机身参考点平移 {shift:.3f}m，"
                                       f"转角 {math.degrees(rotation):.1f}°，上限 0.180m / 12.0°）")
            self.last_anchor = anchor
            self.verify_turn_direction()

            if self.first_step is not None:
                started, raw_start, direction = self.first_step
                raw = self.lookup(ODOM, BASE)
                dx, dy = raw[0] - raw_start[0], raw[1] - raw_start[1]
                forward = math.cos(direction) * dx + math.sin(direction) * dy
                sideways = math.cos(direction) * dy - math.sin(direction) * dx
                if forward < -0.045 or abs(sideways) > 0.15:
                    raise RuntimeError("首段实机行进方向与路线不一致")
                if forward >= self.first_step_required:
                    self.first_step = None
                    print(f"已用底盘里程计确认首段前进 {forward:.3f} 米"
                          f"（要求 {self.first_step_required:.3f} 米）。", flush=True)
                elif time.monotonic() - started > 14.0:
                    raise RuntimeError(
                        "首段没有收到足够的实机前进里程计反馈。"
                        f"{time.monotonic() - started:.1f} 秒内，航点节点从 {SCOPE}/limited_cmd "
                        f"收到 {self.first_step_velocity_samples} 条指令，"
                        f"其中 {self.first_step_forward_commands} 条 vx > 0.02 m/s，"
                        f"前进指令峰值 {self.first_step_peak_vx:.3f} m/s。"
                        f"里程计前向位移 {forward:+.3f} m（要求 {self.first_step_required:.3f} m），"
                        f"侧向位移 {sideways:+.3f} m，底盘状态 {self.body}。"
                        "运动主机是否收到速度 UDP 需另行核实。"
                    )

    def wait(self, future, description, timeout, watch=False, terminal_turn=None, turn_position_limit=None):
        deadline = time.monotonic() + timeout
        next_turn_check = 0.0
        while not future.done():
            if time.monotonic() >= deadline:
                raise RuntimeError(f"{description}超时")
            self.route_executor.spin_once(timeout_sec=0.025)
            if watch:
                self.verify_inputs(require_arm=True)
            if terminal_turn is not None and not future.done() and time.monotonic() >= next_turn_check:
                now = time.monotonic()
                next_turn_check = now + 0.09
                self.check_terminal_turn(terminal_turn, now, turn_position_limit)
        result = future.result()
        if result is None:
            raise RuntimeError(f"{description}没有返回结果")
        return result

    def check_terminal_turn(self, guard, now, position_limit=None):
        map_pose, odom_pose, stamp = self.lookup_waypoint_pose()
        if position_limit is not None:
            problem = guard.position_error(stamp * 1e-9, map_pose, odom_pose, position_limit)
            if problem:
                raise RuntimeError(problem)
        if now - self.turn_command[0] > 0.20:
            return
        problem = guard.observe(stamp * 1e-9, map_pose, odom_pose[2], self.linear_command, self.turn_command[1])
        if problem:
            raise RuntimeError(problem)

    def pose(self, xyz, frame="map"):
        x, y, yaw = xyz
        goal = PoseStamped()
        goal.header.frame_id = frame
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = x, y
        goal.pose.orientation.z, goal.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return goal

    def ready(self, initial):
        deadline = time.monotonic() + 12.0
        while True:
            self.route_executor.spin_once(timeout_sec=0.1)
            try:
                self.verify_inputs()
                current = self.lookup("map", BASE)
                pending = [client.call_async(GetState.Request()) for client in self.lifecycle.values()
                           if client.service_is_ready()]
                active = len(pending) == len(self.lifecycle) and all(
                    self.wait(result, "Nav2 生命周期", 1).current_state.id == 3
                    for result in pending
                )
                if active and self.planner.server_is_ready() and self.navigator.server_is_ready():
                    break
                error = "Nav2 规划器、控制器或导航动作还没激活"
            except RuntimeError as exc:
                error = str(exc)
            if time.monotonic() >= deadline:
                raise RuntimeError(error)
        offset = math.dist(initial[:2], current[:2])
        yaw = abs(angle(initial[2], current[2]))
        print(f"当前距保存起点 {offset:.3f} 米，朝向差 {math.degrees(yaw):.1f}°",
              flush=True)
        return current

    def preflight(self, current, goal, label="首段", *, watch=False):
        request = ComputePathToPose.Goal()
        request.use_start = True
        request.start, request.goal = self.pose(current), self.pose(goal)
        request.planner_id = "GridBased"
        handle = self.wait(self.planner.send_goal_async(request), f"{label}规划请求", 0.75 if watch else 5, watch=watch)
        if not handle.accepted:
            raise RuntimeError(f"Nav2 拒绝{label}规划")
        reply = self.wait(handle.get_result_async(), f"{label}规划", 0.75 if watch else 8, watch=watch)
        path = reply.result.path
        if reply.status != GoalStatus.STATUS_SUCCEEDED or path.header.frame_id != "map" or not path.poses:
            raise RuntimeError(f"NavFn 未能在 map 中规划{label}")
        if any(p.header.frame_id not in ("", "map") for p in path.poses):
            raise RuntimeError(f"{label} 路径坐标系不一致")
        xy = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
        if (not all(math.isfinite(v) for point in xy for v in point)
                or math.dist(xy[0], current[:2]) > TURN_MARGIN_XY
                or math.dist(xy[-1], goal[:2]) > TURN_MARGIN_XY):
            raise RuntimeError(f"{label} 路径无效或起终点不匹配")
        # NavFn can start on the nearest grid cell. Anchor the lookahead at the measured body.
        return [current[:2], *xy]

    def wait_for_motion_services(self):
        deadline = time.monotonic() + 3.0
        # DDS service discovery must not starve this node's TF and safety subscriptions.
        while not (self.arm.service_is_ready() and self.disarm.service_is_ready()
                   and self.hold_service.service_is_ready()):
            if time.monotonic() >= deadline:
                raise RuntimeError("速度桥未就绪")
            self.route_executor.spin_once(timeout_sec=0.025)

    def set_stationary_hold(self, enabled):
        now = time.monotonic()
        if enabled and self.hold_renew_at is not None and now < self.hold_renew_at:
            return
        if not self.armed or self.active_goal is not None:
            raise RuntimeError("停车观察时控制权或动作状态已经改变")
        request = SetBool.Request(data=enabled)
        reply = self.wait(self.hold_service.call_async(request), "零速观察服务", .35, watch=True)
        if not reply.success:
            raise RuntimeError(f"速度桥拒绝零速观察请求：{reply.message}")
        self.hold_renew_at = now + .25 if enabled else None

    def perform_action(self, client, goal, label, timeout, hardware, terminal_turn=None,
                       turn_position_limit=None):
        self.active_goal = self.wait(client.send_goal_async(goal), f"{label} 接收", 5)
        if not self.active_goal.accepted:
            self.active_goal = None
            raise RuntimeError(f"Nav2 拒绝目标 {label}")
        result = self.wait(self.active_goal.get_result_async(), label, timeout,
                           watch=hardware, terminal_turn=terminal_turn,
                           turn_position_limit=turn_position_limit)
        self.active_goal = None
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f"{label} 未到达，Nav2 状态 {result.status}")

    def read_goal_limits(self):
        # Read back the live controller parameters, not just the mounted YAML.
        expected = {
            "start_position_checker.xy_goal_tolerance": TURN_MARGIN_XY,
            "start_position_checker.yaw_goal_tolerance": 3.15,
            "terminal_heading_checker.xy_goal_tolerance": WAYPOINT_SETTLE_XY,
            "terminal_heading_checker.yaw_goal_tolerance": CONTROL_YAW,
            "AlignHeading.rotate_to_heading_angular_vel": 0.18,
            "AlignHeading.max_angular_accel": 0.08,
            "FollowPath.lookahead_dist": LOOKAHEAD,
            "FollowPath.use_velocity_scaled_lookahead_dist": False,
            "FollowPath.use_collision_detection": True,
            "AlignHeading.use_collision_detection": True,
        }
        request = GetParameters.Request()
        request.names = list(expected)
        if not self.controller_params.wait_for_service(timeout_sec=2.0):
            raise RuntimeError("无法读取 Nav2 控制器参数")
        reply = self.wait(self.controller_params.call_async(request), "读取控制器参数", 2)
        if len(reply.values) != len(expected):
            raise RuntimeError("控制器参数不完整")
        for (name, goal), value in zip(expected.items(), reply.values):
            if isinstance(goal, bool):
                valid = value.type == ParameterType.PARAMETER_BOOL and value.bool_value == goal
            else:
                valid = value.type == ParameterType.PARAMETER_DOUBLE and math.isclose(value.double_value, goal)
            if not valid:
                raise RuntimeError(f"运行中的控制器参数 {name} 与候选配置不符")
        print(f"全航点进点目标 {TURN_MARGIN_XY:.3f} 米，前视 {LOOKAHEAD:.3f} 米，"
              f"验收 {WAYPOINT_SETTLE_XY:.3f} 米、{math.degrees(SETTLE_YAW_MAX):.1f}°。", flush=True)

    def save_diagnostic_snapshot(self):
        client = self.create_client(Snapshot, "/rosbag2_recorder/snapshot")
        if not client.wait_for_service(timeout_sec=2.0):
            print("导航诊断录制服务未就绪。", file=sys.stderr, flush=True)
            return
        try:
            result = self.wait(client.call_async(Snapshot.Request()), "保存导航诊断", 5)
            if result.success:
                print("已保存停车前后的导航诊断录包。", flush=True)
            else:
                print("导航诊断录包保存失败。", file=sys.stderr, flush=True)
        except RuntimeError as exc:
            print(str(exc), file=sys.stderr, flush=True)

    def wait_for_turn_standstill(self, label, hardware, *, allow_idle=False, target, guard=None):
        self.turn_evidence = None
        started = time.monotonic()
        deadline = started + LIVE_STANDSTILL_TIMEOUT
        observing = False
        still_since = None
        stopped_origin = None
        capture_floor = None
        previous_tf_stamp = None
        observed_zero = allow_idle
        reason = "等待零速和腿部里程计停稳"
        while time.monotonic() < deadline:
            self.route_executor.spin_once(timeout_sec=0.025)
            if hardware:
                self.verify_inputs(require_arm=True)
            now = time.monotonic()
            idle = observed_zero and self.active_goal is None
            observed_zero = standstill_command_ready(now - self.turn_command[0], self.linear_command,
                                                      self.turn_command[1], idle)
            try:
                pose, odom, stamp = self.lookup_waypoint_pose()
                latest_odom = self.lookup(ODOM, BASE)
            except RuntimeError as exc:
                if observing or guard is not None:
                    raise RuntimeError(f"{label} 零速观察期间同步位姿不可用：{exc}") from exc
                still_since = None
                reason = str(exc)
                continue
            if guard is not None:
                self.check_position(label, target, pose, odom, stamp, guard)
            if (not observed_zero or self.active_goal is not None
                    or pose_changed(latest_odom, odom, TURN_STANDSTILL_XY, TURN_POSE_CONSISTENCY_YAW)
                    or (previous_tf_stamp is not None and stamp < previous_tf_stamp)):
                if observing:
                    raise RuntimeError(f"{label} 零速观察期间速度、腿部里程计或 TF 时间发生变化")
                still_since = None
                previous_tf_stamp = stamp
                reason = "零速、腿部里程计或同步位姿尚未稳定"
                continue
            previous_tf_stamp = stamp
            if stopped_origin is None:
                stopped_origin = odom
            if observing and (
                    pose_changed(odom, stopped_origin, STATIONARY_REBASE_MAX_XY, STATIONARY_REBASE_MAX_YAW)
                    or pose_changed(latest_odom, stopped_origin, STATIONARY_REBASE_MAX_XY, STATIONARY_REBASE_MAX_YAW)):
                raise RuntimeError(f"{label} 零速观察期间离首次停车基准的位移或偏航超限")
            if hardware and observing:
                self.set_stationary_hold(True)
            if (still_since is None or pose_changed(odom, still_odom, TURN_STANDSTILL_XY, TURN_STANDSTILL_YAW)
                    or pose_changed(latest_odom, still_odom, TURN_STANDSTILL_XY, TURN_STANDSTILL_YAW)):
                still_since, still_stamp, still_odom = now, stamp, odom
                capture_floor = None
            if capture_floor is None:
                if (now - still_since >= WAYPOINT_SETTLE_PERIOD
                        and stamp - still_stamp >= int(WAYPOINT_SETTLE_PERIOD * 1e9)):
                    if hardware and self.first_step is not None:
                        _, start, heading = self.first_step
                        forward = ((odom[0] - start[0]) * math.cos(heading)
                                   + (odom[1] - start[1]) * math.sin(heading))
                        raise RuntimeError(f"{label} 到点停车后首步反馈不足，前向里程计 {forward:.3f} 米"
                                           f"（要求 {self.first_step_required:.3f} 米）")
                    capture_floor = self.get_clock().now().nanoseconds
                    if not observing:
                        deadline = started + TURN_READY_TIMEOUT
                        observing = True
                    reason = "等待停稳后采集的有效定位"
                continue

            # Leg odometry established standstill. One valid map estimate is
            # enough to plan the handoff at the robot's stationary position.
            capture = self.anchor_capture_ns
            if capture is None or self.anchor_pose is None or capture <= capture_floor:
                reason = "等待停稳后采集的有效定位"
                continue
            if not self.map_fix_matches(pose, odom):
                reason = "锚点与实时 TF 不一致"
                continue
            if not 0 <= stamp - capture <= TURN_FIX_MAX_AGE_NS:
                reason = f"定位与 TF 采样时间差 {(stamp - capture) / 1e9:.3f}s 超出允许范围"
                continue
            try:
                leg = self.tf.lookup_transform(ODOM, BASE, Time(nanoseconds=capture)).transform
            except TransformException:
                reason = "缺少采样时刻腿部里程计"
                continue
            p, q = leg.translation, leg.rotation
            at_capture = (p.x, p.y, 2 * math.atan2(q.z, q.w))
            if not all(map(math.isfinite, at_capture)) or pose_changed(at_capture, still_odom, TURN_STANDSTILL_XY, TURN_STANDSTILL_YAW):
                raise RuntimeError(f"{label} 雷达采样时机身里程计已离开停稳位置")
            sample_sequence = self.anchor_sequence
            samples = (apply_odom_delta(self.anchor_pose, (0., 0., 0.), at_capture),)
            if hardware:
                self.set_stationary_hold(False)
                if self.anchor_sequence != sample_sequence:
                    continue
            if time.monotonic() >= deadline:
                reason = "有效定位在观察期限后才就绪"
                break
            self.turn_evidence = (label, tuple(target), sample_sequence, pose, odom, samples)
            print(f"{label} 停稳取样通过，腿部里程计停稳 {now - still_since:.3f}s，"
                  f"定位与 TF 采样时间差 {(stamp - capture) / 1e9:.3f}s。", flush=True)
            return pose
        if observing:
            raise RuntimeError(f"{label} 停稳后未取得可用于转向的定位（{reason}）")
        raise RuntimeError(f"{label} 到点后未停稳，未进入朝向对准（{reason}）")

    def checked_turn_pose(self, label, target, hardware):
        if hardware and self.first_step is not None:
            self.verify_inputs(require_arm=True)
            if self.first_step is not None:
                raise RuntimeError(f"{label} 转身前未核实进点的前进位移")
        proof = self.turn_evidence
        self.turn_evidence = None
        if proof is None or proof[:3] != (label, tuple(target), self.anchor_sequence):
            raise RuntimeError(f"{label} 缺少本次停稳后的有效定位复核")
        current, odom, stamp = self.lookup_waypoint_pose()
        if (self.active_goal is not None or abs(self.linear_command) > 0.008 or abs(self.turn_command[1]) > 0.025
                or not self.map_fix_matches(current, odom)
                or self.anchor_capture_ns is None or not 0 <= stamp - self.anchor_capture_ns <= TURN_FIX_MAX_AGE_NS
                or pose_changed(odom, proof[4], TURN_STANDSTILL_XY, TURN_STANDSTILL_YAW)
                or pose_changed(self.lookup(ODOM, BASE), proof[4], TURN_STANDSTILL_XY, TURN_STANDSTILL_YAW)
                or pose_changed(current, proof[3], APPROACH_CORRECTION_XY, TURN_POSE_CONSISTENCY_YAW)):
            raise RuntimeError(f"{label} 定位复核后位姿或速度改变，未发出转向目标")
        return current, odom, stamp, proof[5]

    def heading_goal(self, odom, yaw, checker):
        goal = FollowPath.Goal()
        goal.controller_id = "AlignHeading"
        goal.goal_checker_id = checker
        fixed_pose = self.pose((*odom[:2], yaw), frame=ODOM)
        fixed_pose.header.stamp = Time().to_msg()
        goal.path = NavPath(header=fixed_pose.header, poses=[fixed_pose])
        return goal

    def approach_goal(self, current, target):
        goal = NavigateToPose.Goal()
        dx, dy = target[0] - current[0], target[1] - current[1]
        inbound = math.atan2(dy, dx) if math.hypot(dx, dy) > 0.01 else current[2]
        goal.pose = self.pose((*target[:2], inbound))
        goal.behavior_tree = "/nav_runtime/navigate_start_position.xml"
        return goal

    def settled_plan(self, label, current, odom, stamp, target, next_target, hardware):
        if next_target is None:
            return target[2], current, odom, stamp
        path = self.preflight(current, next_target, f"{label} 出段", watch=hardware)
        # A fix and TF travel on different queues. Use the existing pair if
        # still valid, or let the in-flight pair finish, without a frame quota.
        deadline = time.monotonic() + 0.20
        while True:
            if hardware:
                self.verify_inputs(require_arm=True)
            latest, leg, latest_stamp = self.lookup_waypoint_pose()
            if (self.active_goal is not None or abs(self.linear_command) > 0.008
                    or abs(self.turn_command[1]) > 0.025 or latest_stamp < stamp
                    or pose_changed(latest, current, APPROACH_CORRECTION_XY, TURN_POSE_CONSISTENCY_YAW)
                    or pose_changed(leg, odom, TURN_STANDSTILL_XY, TURN_STANDSTILL_YAW)
                    or pose_changed(self.lookup(ODOM, BASE), odom, TURN_STANDSTILL_XY, TURN_STANDSTILL_YAW)):
                raise RuntimeError(f"{label} 规划期间停姿或定位已变化，出段方向失效")
            if (self.anchor_capture_ns is not None and self.map_fix_matches(latest, leg)
                    and 0 <= latest_stamp - self.anchor_capture_ns <= TURN_FIX_MAX_AGE_NS):
                break
            if time.monotonic() >= deadline:
                raise RuntimeError(f"{label} 规划结束时定位与 TF 未配对")
            self.route_executor.spin_once(timeout_sec=0.015)
        # Use the same fresh pose for the lookahead circle, both position
        # guards and final yaw. Never accept based on a pre-plan measurement.
        path[0] = latest[:2]
        heading = path_heading(latest[:2], path)
        if heading is None:
            raise RuntimeError(f"{label} 出段路径没有有效前视方向")
        return heading, latest, leg, latest_stamp

    @staticmethod
    def turn_guard(label, target, heading, current, odom):
        dx, dy = target[0] - current[0], target[1] - current[1]
        yaw = odom[2] - current[2]
        c, s = math.cos(yaw), math.sin(yaw)
        local_target = (odom[0] + c*dx - s*dy, odom[1] + s*dx + c*dy)
        return TerminalTurnGuard(label, (*target[:2], heading), WAYPOINT_SETTLE_XY,
                                 position_target_odom=local_target, map_ceiling=WAYPOINT_SETTLE_XY,
                                 turn_start_odom=odom, turn_start_map=current)

    @staticmethod
    def check_position(label, target, current, odom, stamp, guard):
        distance = math.dist(target[:2], current[:2])
        if not math.isfinite(distance) or distance > WAYPOINT_SETTLE_XY:
            raise RuntimeError(f"{label} 停稳后地图位置超限，距航点 {distance:.3f} 米")
        if guard is not None:
            problem = guard.position_error(stamp * 1e-9, current, odom, TURN_POSITION_LIMIT)
            if problem:
                raise RuntimeError(problem)

    def finish_waypoint(self, label, target, next_target, hardware, *, idle=False):
        guard = None
        for phase in ("进点", "转后"):
            self.wait_for_turn_standstill(label, hardware, allow_idle=idle, target=target, guard=guard)
            current, odom, stamp, _ = self.checked_turn_pose(label, target, hardware)
            self.check_position(label, target, current, odom, stamp, guard)
            heading, current, odom, latest_stamp = self.settled_plan(
                label, current, odom, stamp, target, next_target, hardware)
            if next_target is not None:
                self.check_position(label, target, current, odom, latest_stamp, guard)
            distance = math.dist(target[:2], current[:2])
            turn = angle(heading, current[2])
            action = check_yaw(turn, guard is not None)
            source = "保存的起步朝向" if next_target is None else "NavFn 出段前视"
            print(f"{label} {source} {math.degrees(heading):.2f}°，当前 {math.degrees(current[2]):.2f}°，"
                  f"角差 {math.degrees(turn):+.2f}°，距点 {distance:.4f} 米，判定 {action}", flush=True)
            if action == "ready":
                print(f"已到达 {label}，位置差 {distance:.4f} 米，"
                      f"朝向差 {abs(math.degrees(turn)):.2f}°。", flush=True)
                return current
            if action == "stop" or phase == "转后":
                raise RuntimeError(f"{label} 连续转向结束后仍超差，已停车")
            guard = self.turn_guard(label, target, heading, current, odom)
            self.check_position(label, target, current, odom, latest_stamp, guard)
            idle = False
            goal = self.heading_goal(odom, odom[2] + turn, "terminal_heading_checker")
            try:
                self.perform_action(self.align_controller, goal, f"{label} 连续转向", 40, hardware,
                                    terminal_turn=guard, turn_position_limit=TURN_POSITION_LIMIT)
            finally:
                print(f"{label} 连续转向观测 {json.dumps(guard.position_diagnostics())}", flush=True)
        raise RuntimeError(f"{label} 未完成验收")

    def follow_remaining(self, goals, hardware, *, after_last=None):
        for index, (label, target) in enumerate(goals):
            next_target = goals[index + 1][1] if index + 1 < len(goals) else after_last
            current = self.lookup("map", BASE)
            idle = can_review_in_place(current, target)
            if not idle:
                if hardware and self.watch_first_forward:
                    distance = math.dist(current[:2], target[:2])
                    self.first_step_required = resume_forward_requirement(distance, TURN_MARGIN_XY)
                print(f"开始前往 {label}", flush=True)
                self.perform_action(self.navigator, self.approach_goal(current, target), label, 95, hardware)
            end = self.finish_waypoint(label, target, next_target, hardware, idle=idle)
        return end

    def run_route(self, initial, goals, *, stop_before_return=False):
        if len(goals) < 3 or goals[0][1][:2] != initial[:2]:
            raise RuntimeError("回环需要至少两个不同航点，且第一个航点与起点重合")
        current = self.ready(initial)
        if not self.align_controller.wait_for_server(timeout_sec=2.0):
            raise RuntimeError("朝向对准使用的 FollowPath 动作未就绪")
        self.read_goal_limits()
        at_start = can_review_in_place(current, initial)
        start_index = 0
        if self.resume_at:
            start_index = next((i for i, (name, _) in enumerate(goals) if name == self.resume_at), -1)
            if not 1 <= start_index < len(goals):
                raise RuntimeError("恢复目标须为路线内的后续航点")
            if not near_resume_leg(current, goals[start_index - 1][1], goals[start_index][1]):
                raise RuntimeError("机器狗已离开中断航点附近")
        name, target = goals[start_index or int(at_start)]
        self.preflight(current, target, f"当前位置 → {name}")
        for (previous, start), (name, goal) in zip(goals, goals[1:]):
            self.preflight(start, goal, f"{previous} → {name}")
            print(f"规划通过 {previous} → {name}", flush=True)
        print("各段规划完成。", flush=True)
        if self.mode == "check":
            print(f"运动主机状态 {self.body}", flush=True)
            return
        hardware = self.mode == "execute"
        if hardware:
            if self.body[0] != 6:
                raise RuntimeError(f"当前没有处于已验证站立状态，状态为 {self.body[0]}")
            self.wait_for_motion_services()
            self.verify_inputs()
            self.lookup("map", ODOM)
            if self.body[0] != 6:
                raise RuntimeError(f"等待速度桥时底盘退出力控状态（{self.body[0]}）")
            self.arm_called = True
            reply = self.wait(self.arm.call_async(Trigger.Request()), "授权速度桥", 3)
            if not reply.success:
                raise RuntimeError(reply.message)
            deadline = time.monotonic() + 1
            while not self.armed and time.monotonic() < deadline:
                self.route_executor.spin_once(timeout_sec=0.05)
            self.watch_first_forward = True
            self.verify_inputs(require_arm=True)

        current = self.lookup("map", BASE)
        if self.resume_at:
            if not near_resume_leg(current, goals[start_index - 1][1], goals[start_index][1]):
                raise RuntimeError("启动时机器狗已离开中断航点附近")
        else:
            if can_review_in_place(current, initial) != at_start:
                raise RuntimeError("启动时起点位姿发生变化，请重新检查路径")
            self.follow_remaining(goals[:1], hardware, after_last=goals[1][1])
            start_index = 1
            self.watch_first_forward = hardware
        if stop_before_return:
            self.follow_remaining(goals[start_index:-1], hardware, after_last=goals[-1][1])
            print(f"隔离仿真结束于 {goals[-2][0]}", flush=True)
            return
        end = self.follow_remaining(goals[start_index:], hardware)
        xy, yaw = math.dist(initial[:2], end[:2]), abs(angle(initial[2], end[2]))
        print(f"回环结束，终点差 {xy:.4f} 米、{math.degrees(yaw):.2f}°", flush=True)

    def stop(self):
        if self.arm_called and self.disarm.service_is_ready():
            try:
                reply = self.wait(self.disarm.call_async(Trigger.Request()), "切断速度输出", 2)
                print(reply.message, flush=True)
            except RuntimeError:
                print("速度桥停止确认超时，等待其看门狗关断。", file=sys.stderr, flush=True)
        if self.active_goal is not None and self.active_goal.accepted:
            try:
                self.wait(self.active_goal.cancel_goal_async(), "取消导航目标", 2)
            except RuntimeError:
                print("未收到导航取消回执。", file=sys.stderr, flush=True)


def interrupt(_signal, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("check", "execute", "simulate"), default="check")
    parser.add_argument("--loop", type=Path, required=True)
    parser.add_argument("--map-dir", type=Path, required=True)
    parser.add_argument("--approach-start", action="store_true")
    parser.add_argument("--resume-at")
    parser.add_argument("--snapshot-on-stop", action="store_true")
    parser.add_argument("--stop-before-return", action="store_true", help="隔离仿真停在最后一个编号航点")
    args = parser.parse_args()
    if args.stop_before_return and (args.mode != "simulate" or args.resume_at):
        parser.error("--stop-before-return requires a full simulation")
    if args.mode == "execute" and not args.approach_start:
        parser.error("execute requires --approach-start")
    if args.mode == "simulate" and set(os.listdir("/sys/class/net")) != {"lo"}:
        raise SystemExit("模拟运行须在禁用外部网络的容器中")
    initial, goals = read_route(args.loop, args.map_dir)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, interrupt)
    node = RouteRunner(args.mode, args.resume_at)
    stop_body_timing = None
    try:
        node.run_route(initial, goals, stop_before_return=args.stop_before_return)
    except (ValueError, RuntimeError, KeyboardInterrupt) as error:
        stop_body_timing = time.monotonic_ns(), tuple(node.body_status_timing)
        print(f"路线已停止。{error or '操作员中断'}", file=sys.stderr, flush=True)
        return 1
    finally:
        node.stop()
        if stop_body_timing is not None:
            node.report_body_status_timing(*stop_body_timing)
        if args.snapshot_on_stop:
            node.save_diagnostic_snapshot()
        node.route_executor.remove_node(node)
        node.route_executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
