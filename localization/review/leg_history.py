"""Pair LiDAR fixes with the leg odometry at their capture times."""

import math
from bisect import bisect_left
from collections import deque
from dataclasses import dataclass


NANOSECONDS = 1_000_000_000
MAX_MATCH_DELAY_NS = 2_250_000_000
MAX_MATCHED_ANCHOR_AGE_NS = 3_500_000_000
MAX_INTERPOLATION_GAP_NS = 100_000_000


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class LegPose:
    stamp_ns: int
    received_ns: int
    pose: tuple
    vx: float
    vy: float


class LegHistory:
    def __init__(self):
        self.samples = deque(maxlen=250)

    def add(self, sample):
        """Return True if a clock or odometry discontinuity invalidates the anchor."""
        reset = False
        if self.samples:
            last = self.samples[-1]
            stamp_gap = sample.stamp_ns - last.stamp_ns
            receive_gap = sample.received_ns - last.received_ns
            jump = math.dist(sample.pose[:2], last.pose[:2])
            yaw_jump = abs(wrap(sample.pose[2] - last.pose[2]))
            reset = (not 0 < stamp_gap <= NANOSECONDS
                     or not 0 < receive_gap <= NANOSECONDS
                     or abs(stamp_gap - receive_gap) > MAX_INTERPOLATION_GAP_NS
                     or jump > 0.25 or yaw_jump > math.radians(30))
            if reset:
                self.samples.clear()
        self.samples.append(sample)
        return reset

    def pose_at(self, stamp_ns):
        index = bisect_left(self.samples, stamp_ns, key=lambda sample: sample.stamp_ns)
        if index < len(self.samples) and self.samples[index].stamp_ns == stamp_ns:
            return self.samples[index]
        if index == 0 or index == len(self.samples):
            return None
        left, right = self.samples[index - 1], self.samples[index]
        gap = right.stamp_ns - left.stamp_ns
        if gap > MAX_INTERPOLATION_GAP_NS:
            return None
        factor = (stamp_ns - left.stamp_ns) / gap
        x, y, yaw = left.pose
        right_x, right_y, right_yaw = right.pose
        return LegPose(
            stamp_ns,
            left.received_ns + int(factor * (right.received_ns - left.received_ns)),
            (x + factor * (right_x - x),
             y + factor * (right_y - y),
             wrap(yaw + factor * wrap(right_yaw - yaw))),
            left.vx + factor * (right.vx - left.vx),
            left.vy + factor * (right.vy - left.vy),
        )


def is_new_match(stamp_ns, now_ns, previous_stamp_ns, max_delay_ns):
    return (stamp_ns > 0 and 0 <= now_ns - stamp_ns <= max_delay_ns
            and (previous_stamp_ns is None or stamp_ns > previous_stamp_ns))


def anchor_is_current(anchor, now_ns, max_age_ns):
    return anchor is not None and 0 <= now_ns - anchor[0] <= max_age_ns
