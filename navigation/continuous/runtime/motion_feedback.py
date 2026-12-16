"""Check chassis response against successfully sent velocity."""

import math


FORWARD_THRESHOLD = 0.02
OBSERVATION_SECONDS = 3.0
MIN_EXPECTED_DISTANCE = 0.06
MIN_OBSERVED_DISTANCE = 0.015
MIN_OBSERVED_ROTATION = math.radians(10)
TURN_RATE_THRESHOLD = 0.05
MIN_EXPECTED_TURN = 0.15
MIN_OBSERVED_TURN = math.radians(3)


class ForwardResponse:
    def __init__(self, command_timeout):
        self.command_timeout = command_timeout
        self.reset()

    def reset(self):
        self.start_pose = None
        self.start_time = None
        self.last_sent = None
        self.last_speed = 0.0
        self.commands = 0
        self.peak_speed = 0.0
        self.expected_distance = 0.0
        self.translation = 0.0
        self.rotation = 0.0

    def sent(self, now, forward, pose):
        """Record a local UDP send. Return measured response for a full window."""
        if forward <= FORWARD_THRESHOLD:
            self.reset()
            return None
        if self.last_sent is not None and now - self.last_sent >= self.command_timeout:
            self.reset()
        if self.last_sent is None:
            self.start_pose = pose
            self.start_time = now
        else:
            self.expected_distance += self.last_speed * (now - self.last_sent)
        self.last_sent = now
        self.last_speed = forward
        self.commands += 1
        self.peak_speed = max(self.peak_speed, forward)
        # Motion during a curved approach can be primarily angular. The route
        # runner separately checks the direction of forward and terminal turns.
        self.translation = max(self.translation, math.dist(pose[:2], self.start_pose[:2]))
        yaw_delta = pose[2] - self.start_pose[2]
        self.rotation = max(self.rotation, abs(math.atan2(math.sin(yaw_delta), math.cos(yaw_delta))))
        elapsed = now - self.start_time
        if elapsed < OBSERVATION_SECONDS or self.expected_distance < MIN_EXPECTED_DISTANCE:
            return None

        result = {
            "elapsed_s": round(elapsed, 4),
            "forward_datagrams_sent": self.commands,
            "peak_forward_m_s": round(self.peak_speed, 5),
            "expected_forward_m": round(self.expected_distance, 5),
            "observed_translation_m": round(self.translation, 5),
            "observed_yaw_deg": round(math.degrees(self.rotation), 3),
            "motion_observed": (
                self.translation >= MIN_OBSERVED_DISTANCE or self.rotation >= MIN_OBSERVED_ROTATION
            ),
        }
        self.reset()
        return result


class TurnResponse:
    def __init__(self, command_timeout):
        self.command_timeout = command_timeout
        self.reset()

    def reset(self):
        self.started_at = None
        self.started_yaw = None
        self.direction = None
        self.last_sent = None
        self.last_rate = 0.0
        self.commands = 0
        self.expected_turn = 0.0
        self.observed_turn = 0.0

    def sent(self, now, forward, yaw_rate, yaw):
        """Return feedback for a sustained, nearly stationary turn."""
        rate = abs(yaw_rate)
        if forward > FORWARD_THRESHOLD or rate < TURN_RATE_THRESHOLD:
            self.reset()
            return None
        direction = math.copysign(1.0, yaw_rate)
        if self.last_sent is not None and (
            direction != self.direction or now - self.last_sent >= self.command_timeout
        ):
            self.reset()
        if self.last_sent is None:
            self.started_at = now
            self.started_yaw = yaw
            self.direction = direction
        else:
            self.expected_turn += self.last_rate * (now - self.last_sent)
        self.last_sent = now
        self.last_rate = rate
        self.commands += 1
        delta = yaw - self.started_yaw
        signed_turn = direction * math.atan2(math.sin(delta), math.cos(delta))
        self.observed_turn = max(self.observed_turn, signed_turn)
        elapsed = now - self.started_at
        if elapsed < OBSERVATION_SECONDS or self.expected_turn < MIN_EXPECTED_TURN:
            return None

        result = {
            "elapsed_s": round(elapsed, 4),
            "turn_datagrams_sent": self.commands,
            "turn_direction": "left" if direction > 0 else "right",
            "expected_turn_deg": round(math.degrees(self.expected_turn), 3),
            "observed_same_direction_turn_deg": round(math.degrees(self.observed_turn), 3),
            "motion_observed": self.observed_turn >= MIN_OBSERVED_TURN,
        }
        self.reset()
        return result
