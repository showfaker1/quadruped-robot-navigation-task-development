"""Check body motion and map position during a single waypoint's terminal turn."""

import math


def angle_difference(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def project_body_motion(turn_start_map, turn_start_odom, odom_pose):
    """Advance the map pose using only leg odometry and the starting transform."""
    dx = odom_pose[0] - turn_start_odom[0]
    dy = odom_pose[1] - turn_start_odom[1]
    rotation = angle_difference(turn_start_map[2], turn_start_odom[2])
    c, s = math.cos(rotation), math.sin(rotation)
    return (turn_start_map[0] + c * dx - s * dy, turn_start_map[1] + s * dx + c * dy,
            turn_start_map[2] + angle_difference(odom_pose[2], turn_start_odom[2]))


class TerminalTurnGuard:
    def __init__(self, label, target, xy_tolerance, *, position_target_odom=None,
                 map_ceiling=None,
                 turn_start_odom=None, turn_start_map=None):
        if (turn_start_odom is None) != (turn_start_map is None):
            raise ValueError("turn start requires synchronized map and odometry poses")
        if turn_start_odom is not None and any(len(pose) != 3 or not all(map(math.isfinite, pose))
                                               for pose in (turn_start_odom, turn_start_map)):
            raise ValueError("invalid turn start pose")
        self.label = label
        self.target = target
        self.entry_distance = xy_tolerance
        self.exit_distance = xy_tolerance + 0.10
        self.inside = False
        self.previous_time = None
        self.reference = None
        self.peak_error = 0.0
        self.suspect_since = None
        self.position_target_odom = position_target_odom
        self.map_ceiling = map_ceiling
        self.turn_start_odom = tuple(turn_start_odom) if turn_start_odom is not None else None
        self.turn_start_map = tuple(turn_start_map) if turn_start_map is not None else None
        self.last_position_time = None
        self.previous_leg_xy = self.turn_start_odom[:2] if self.turn_start_odom is not None else None
        self.position_samples = 0
        self.map_goal_distance_m = None
        self.odom_goal_distance_m = None
        self.body_displacement_m = None
        self.peak_body_displacement_m = None
        self.body_travel_m = 0.0 if self.turn_start_odom is not None else None
        self.map_correction_m = None
        self.peak_map_correction_m = None
        self.map_correction_yaw_rad = None

    def position_diagnostics(self):
        """Return synchronized position metrics, in meters and radians."""
        return {
            "samples": self.position_samples,
            "map_goal_distance_m": self.map_goal_distance_m,
            "odom_goal_distance_m": self.odom_goal_distance_m,
            "body_displacement_m": self.body_displacement_m,
            "peak_body_displacement_m": self.peak_body_displacement_m,
            "body_travel_m": self.body_travel_m,
            "map_correction_m": self.map_correction_m,
            "peak_map_correction_m": self.peak_map_correction_m,
            "map_correction_yaw_rad": self.map_correction_yaw_rad,
        }

    def _update_position_metrics(self, sample_time, map_position, odom_position, map_distance, odom_distance):
        self.map_goal_distance_m = map_distance
        self.odom_goal_distance_m = odom_distance
        if self.turn_start_odom is not None:
            predicted = project_body_motion(self.turn_start_map, self.turn_start_odom, odom_position)
            self.body_displacement_m = math.dist(self.turn_start_odom[:2], odom_position[:2])
            self.peak_body_displacement_m = max(self.peak_body_displacement_m or 0.0, self.body_displacement_m)
            self.map_correction_m = math.dist(predicted[:2], map_position[:2])
            self.peak_map_correction_m = max(self.peak_map_correction_m or 0.0, self.map_correction_m)
            self.map_correction_yaw_rad = angle_difference(map_position[2], predicted[2])
            if sample_time != self.last_position_time:
                self.body_travel_m += math.dist(self.previous_leg_xy, odom_position[:2])
                self.previous_leg_xy = tuple(odom_position[:2])
        if sample_time != self.last_position_time:
            self.position_samples += 1
            self.last_position_time = sample_time

    def _position_details(self, map_distance, odom_distance):
        details = [f"地图距航点 {map_distance:.3f} 米"]
        if odom_distance is not None:
            details.append(f"腿部里程计距航点 {odom_distance:.3f} 米")
        if self.body_displacement_m is not None:
            details.append(f"机身相对起转点位移 {self.body_displacement_m:.3f} 米"
                           f"（最大 {self.peak_body_displacement_m:.3f} 米）")
            details.append(f"地图修正 {self.map_correction_m:.3f} 米"
                           f"（最大 {self.peak_map_correction_m:.3f} 米）")
        return "，".join(details)

    def position_error(self, sample_time, map_position, odom_position, limit):
        pose_terms = 3 if self.turn_start_odom is not None else 2
        if (not math.isfinite(sample_time) or len(map_position) < pose_terms or len(odom_position) < pose_terms
                or not all(map(math.isfinite, (*map_position[:pose_terms], *odom_position[:pose_terms])))):
            return f"{self.label} 转向中同步位姿无效"
        if self.last_position_time is not None and sample_time < self.last_position_time:
            return f"{self.label} 转向中同步位姿时间倒退"

        map_distance = math.dist(map_position[:2], self.target[:2])
        odom_distance = (math.dist(odom_position[:2], self.position_target_odom)
                         if self.position_target_odom is not None else None)
        self._update_position_metrics(sample_time, map_position, odom_position, map_distance, odom_distance)
        if self.body_displacement_m is not None and self.body_displacement_m > limit:
            return (f"{self.label} 转向中机身偏移超限，超过起转点位移上限 {limit:.3f} 米，"
                    f"{self._position_details(map_distance, odom_distance)}")
        if odom_distance is not None and odom_distance > limit:
            return (f"{self.label} 转向中机身偏移超限，超过腿部里程计距航点上限 {limit:.3f} 米，"
                    f"{self._position_details(map_distance, odom_distance)}")
        map_ceiling = limit + 0.05 if self.map_ceiling is None else self.map_ceiling
        if map_distance > map_ceiling:
            return (f"{self.label} 转向中地图位置超限，超过地图硬上限 {map_ceiling:.3f} 米，"
                    f"{self._position_details(map_distance, odom_distance)}")
        return None

    def observe(self, sample_time, pose, odom_yaw, forward, angular):
        if sample_time == self.previous_time:
            return None
        if self.previous_time is not None and not 0 < sample_time - self.previous_time <= 0.40:
            self.inside = False
            self.reference = None
        self.previous_time = sample_time

        distance = math.dist(pose[:2], self.target[:2])
        if distance <= self.entry_distance:
            self.inside = True
        elif distance > self.exit_distance:
            self.inside = False
        if not self.inside or abs(forward) > 0.04 or abs(angular) < math.radians(2):
            self.reference = None
            self.suspect_since = None
            return None

        error = abs(angle_difference(self.target[2], pose[2]))
        # Start a new observation when alignment improves meaningfully.
        # Small corrections from map matching can make an otherwise steady turn noisy.
        if (self.reference is None or error < self.reference[1]
                or self.peak_error - error > math.radians(8)):
            self.reference = sample_time, error, pose[2], odom_yaw
            self.peak_error = error
            self.suspect_since = None
            return None
        self.peak_error = max(self.peak_error, error)
        started, first_error, map_start, odom_start = self.reference
        map_turn = angle_difference(pose[2], map_start)
        leg_turn = angle_difference(odom_yaw, odom_start)
        error_growth = error - first_error
        # Require independently observed body rotation in the current commanded
        # direction. A map correction alone must not qualify.
        diverges = (
            sample_time - started >= 2.0
            and error_growth >= math.radians(25)
            and abs(leg_turn) >= math.radians(20)
            and angular * leg_turn > 0 and map_turn * leg_turn > 0
        )
        if not diverges:
            self.suspect_since = None
            return None
        if self.suspect_since is None:
            self.suspect_since = sample_time
        if sample_time - self.suspect_since < 0.50:
            return None
        return (
            f"{self.label} 末端转向偏离：距目标 {distance:.3f} 米，"
            f"{sample_time - started:.1f} 秒内朝向误差由 {math.degrees(first_error):.1f}°"
            f"增至 {math.degrees(error):.1f}°，腿部里程计转角 {math.degrees(leg_turn):+.1f}°"
        )
