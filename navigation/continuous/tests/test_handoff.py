"""Run with Python 3.10+ from any directory. No ROS, network or robot required.

    python -B tests/test_handoff.py

The standalone command writes handoff_results.json beside this file. The
test_* functions can alternatively be collected by pytest without writing JSON.
"""

import ast
import contextlib
import hashlib
import io
import json
import math
from pathlib import Path
import random
import re
import sys
import time


HERE = Path(__file__).resolve().parent
RUNTIME = HERE.parent / "runtime"
SOURCES = ("run_loop.py", "terminal_turn_guard.py", "waypoint_handoff.py")
SEED = 3
TRIALS = 2000


def require(value, message):
    if not value:
        raise AssertionError(message)


def load_runner():
    # Compile just the existing navigation decisions, never the ROS node or main().
    # Import the pure helpers into private namespaces to avoid module-name clashes.
    scope = {"math": math, "time": time, "json": json}
    for name in SOURCES[1:]:
        filename = RUNTIME / name
        namespace = {}
        exec(compile(filename.read_bytes(), str(filename), "exec"), namespace)
        scope.update({key: obj for key, obj in namespace.items() if not key.startswith("_")})
    filename = RUNTIME / SOURCES[0]
    tree = ast.parse(filename.read_bytes(), filename=str(filename))
    methods = {"finish_waypoint", "turn_guard", "check_position", "settled_plan"}
    keep = []
    for node in tree.body:
        if isinstance(node, ast.ImportFrom) and node.module == "waypoint_handoff":
            for alias in node.names:
                scope[alias.asname or alias.name] = scope[alias.name]
        elif isinstance(node, ast.Assign) and all(isinstance(t, ast.Name) and t.id.isupper()
                                                  for t in node.targets):
            keep.append(node)
        elif isinstance(node, ast.FunctionDef) and node.name in {"angle", "pose_changed"}:
            keep.append(node)
        elif isinstance(node, ast.ClassDef) and node.name == "RouteRunner":
            node.bases = []
            node.body = [m for m in node.body if isinstance(m, ast.FunctionDef) and m.name in methods]
            require({m.name for m in node.body} == methods, "RouteRunner API changed")
            keep.append(node)
    exec(compile(ast.Module(body=keep, type_ignores=[]), str(filename), "exec"), scope)
    return scope


R = load_runner()


def sample(yaw_deg, x=0., leg_x=None, latest=None):
    pose = (x, 0., math.radians(yaw_deg))
    odom = (x if leg_x is None else leg_x, 0., pose[2])
    return pose, odom, latest


class OfflineRunner(R["RouteRunner"]):
    """Supply synchronized stop poses and straight paths, record requested turns."""

    active_goal = align_controller = None
    linear_command = 0.
    turn_command = (0., 0.)

    def __init__(self, samples):
        self.samples = iter(samples)
        self.calls = []
        self.requested_yaws = []
        self.stamp = 0

    def wait_for_turn_standstill(self, *args, **kwargs):
        pass  # Samples represent already settled poses.

    def checked_turn_pose(self, label, target, hardware):
        pose, odom, latest = next(self.samples)
        self.stamp += 1_000_000_000
        self.anchor_capture_ns = self.stamp
        self.latest = (latest or (pose, odom))[:2]
        return pose, odom, self.stamp, None

    def preflight(self, start, end, label, *, watch):
        return [start[:2], end[:2]]

    def lookup_waypoint_pose(self):
        return *self.latest, self.stamp + 1_000_000

    def lookup(self, parent, child):
        return self.latest[1]

    def map_fix_matches(self, pose, odom):
        return True  # Sensor/TF pairing is tested separately by the bag replay.

    def heading_goal(self, odom, yaw, checker):
        return checker, yaw

    def perform_action(self, client, goal, *args, **kwargs):
        self.calls.append(goal[0])
        self.requested_yaws.append(goal[1])
        require(len(self.calls) == 1, "A second turn was requested at a single waypoint")
        require(kwargs["turn_position_limit"] == .20, "Unexpected odometry limit")


STOP = "连续转向结束后仍超差，已停车"
CASES = [
    ("already_aligned_30cm", [sample(0, .30)], None, 0),
    ("inside_final_yaw_outside_controller_yaw", [sample(-14.3, .11)], None, 0),
    ("continuous_right", [sample(170), sample(5)], None, 1),
    ("continuous_left", [sample(-170), sample(-14.3)], None, 1),
    ("right_residual_14_6_stop", [sample(170), sample(14.6)], STOP, 1),
    ("left_residual_14_6_stop", [sample(-170), sample(-14.6)], STOP, 1),
    ("large_residual_stop", [sample(-170), sample(-25.1)], STOP, 1),
    ("post_turn_map_over_30cm", [sample(170), sample(0, .301, .05)], "地图位置超限", 1),
    ("odom_to_goal_after_turn", [sample(-170, .1), sample(-9, .1, .21)], "距航点上限", 1),
    ("odom_from_start_after_turn", [sample(-170, .1), sample(-9, .1, -.11)], "起转点位移上限", 1),
    ("cross_30cm_during_plan", [sample(14.2, .299, latest=sample(14.2, .301))], "地图位置超限", 0),
    ("cross_yaw_during_plan", [sample(14.2, .1, latest=sample(14.5, .1)), sample(12, .1)], None, 1),
    ("post_turn_cross_yaw_during_plan", [sample(170), sample(14.2, latest=sample(14.5))], STOP, 1),
    ("post_turn_odom_cross_20cm_during_plan",
     [sample(-170, .1), sample(0, .1, .199, latest=sample(0, .1, .201))], "距航点上限", 1),
    ("return_wrap_at_180", [sample(179)], None, 0, -179.),
    ("return_to_saved_heading", [sample(0), sample(88)], None, 1, 90.),
    ("return_heading_over_limit", [sample(0), sample(75)], STOP, 1, 90.),
]


def run_cases():
    results = []
    for name, samples, reason, count, *saved_yaw in CASES:
        runner = OfflineRunner(samples)
        error = None
        yaw = math.radians(saved_yaw[0]) if saved_yaw else 0.
        outgoing = None if saved_yaw else (1., 0., 0.)
        with contextlib.redirect_stdout(io.StringIO()) as trace:
            try:
                runner.finish_waypoint("test", (0., 0., yaw), outgoing, False)
            except RuntimeError as exc:
                error = str(exc)
        require((reason is None and error is None) or (reason and error and reason in error),
                f"{name}: expected {reason!r}, observed {error!r}")
        expected = ["terminal_heading_checker"] * count
        require(runner.calls == expected, f"{name}: unexpected controller calls {runner.calls}")
        for goal_yaw in runner.requested_yaws:
            require(abs(math.remainder(goal_yaw - yaw, math.tau)) < 1e-10, f"{name}: wrong yaw")
        decisions = re.findall(r"判定 (\w+)", trace.getvalue())
        require("trim" not in decisions and decisions.count("turn") == count, f"{name}: {decisions}")
        if reason == STOP:
            require(decisions == ["turn", "stop"], f"{name}: missing explicit stop")
        if not reason:
            require(decisions[-1] == "ready", f"{name}: missing acceptance")
        results.append(dict(case=name, controllers=runner.calls, decisions=decisions,
                            expected_stop=reason, observed_stop=error))
    return results


def contract_checks():
    """Compare the program limits with the shipped controller settings."""
    require(R["CONTROL_YAW"] == .10 and R["YAW_LIMIT"] == .25, "Yaw limits changed")
    require(R["POSITION_LIMIT"] == .30 and R["LOOKAHEAD"] == .30, "Distance limits changed")
    yaml = (RUNTIME / "nav2_runtime.yaml").read_text(encoding="utf-8")
    require("departure_heading_checker" not in yaml, "Old correction checker remains")
    block = yaml.split("      terminal_heading_checker:\n", 1)[1].split("      FollowPath:\n", 1)[0]
    require(re.search(r"(?m)^        yaw_goal_tolerance:\s*0\.10\s*$", block),
            "Terminal control must target 0.10 radians")
    check = R["check_yaw"]
    for sign in (-1, 1):
        for turned in (False, True):
            require(check(sign * .25, turned) == "ready", "Inclusive yaw boundary")
            require(check(sign * math.nextafter(.25, math.inf), turned) == ("stop" if turned else "turn"),
                    "Invalid decision just past the yaw threshold")
            require(check(sign * math.inf, turned) == "stop" and check(math.nan, turned) == "stop",
                    "Nonfinite angle accepted")
    origin = (0., 0.)
    for path in ([], [origin], [origin, (.12, 0.)], [origin, (math.nan, 1.)],
                 [(.1, 0.), (1., 0.)]):
        require(R["path_heading"](origin, path) is None, "Invalid or ambiguous route accepted")
    return dict(control_yaw_rad=.10, final_yaw_rad=.25, max_turns_per_waypoint=1,
                invalid_path_cases=5, yaw_boundaries_checked=True)


def geometry_trials():
    # A 16cm segment followed by a 90-degree left turn crosses the 30cm
    # lookahead circle at a known angle. Repeat with translations and rotations.
    rng = random.Random(SEED)
    worst = 0.
    for i in range(TRIALS):
        x, y = rng.uniform(-80, 80), rng.uniform(-80, 80)
        u = rng.uniform(-math.pi, math.pi)
        a = x, y
        b = x + .16 * math.cos(u), y + .16 * math.sin(u)
        c = b[0] - .65 * math.sin(u), b[1] + .65 * math.cos(u)
        heading = R["path_heading"](a, [a, a, b, b, c])
        require(heading is not None, f"trial {i}: no heading")
        error = abs(math.remainder(heading - (u + math.acos(.16 / .30)), math.tau))
        require(error < 1e-10, f"trial {i}: error {error}")
        worst = max(worst, error)
    return dict(seed=SEED, passed=TRIALS, max_error_rad=worst)


def test_handoff():
    run_cases()


def test_lookahead():
    geometry_trials()


def test_contract():
    contract_checks()


if __name__ == "__main__":
    results = {
        "scope": "Offline decisions with synthetic settled input and straight plans. No ROS or hardware.",
        "sha256": {name: hashlib.sha256((RUNTIME / name).read_bytes()).hexdigest()
                   for name in (*SOURCES, "nav2_runtime.yaml")},
        "python": sys.version.split()[0],
        "cases": run_cases(),
        "geometry": geometry_trials(),
        "contract": contract_checks(),
    }
    results["passed"] = len(results["cases"])
    output = HERE / "handoff_results.json"
    output.write_text(json.dumps(results, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f'{results["passed"]} cases, {TRIALS} lookahead trials passed. {output.name}')
