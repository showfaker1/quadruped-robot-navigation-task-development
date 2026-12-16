"""Pure geometry. No point numbers, per-map exceptions, or direct-line fallbacks."""
from math import atan2, dist, isfinite, remainder, sqrt, tau

LOOKAHEAD = 0.30
APPROACH = 0.12
POSITION_LIMIT = 0.30
YAW_LIMIT = 0.25
CONTROL_YAW = 0.10


def angle_difference(target, actual):
    return remainder(target - actual, tau)


def check_yaw(error, already_turned):
    """Authorize one continuous controller action at most, never a second turn."""
    if not isfinite(error):
        return "stop"
    if abs(error) <= YAW_LIMIT:
        return "ready"
    return "stop" if already_turned else "turn"


def path_heading(position, path):
    """Intersect the planned outgoing path with the fixed RPP lookahead circle."""
    if len(path) < 2 or len(position) != 2 or not all(map(isfinite, position)):
        return None
    if any(len(p) != 2 or not all(map(isfinite, p)) for p in path):
        return None
    if dist(path[0], position) > 1e-6 or dist(position, path[-1]) <= APPROACH:
        return None
    aim = path[-1]
    for p, q in zip(path, path[1:]):
        if dist(position, q) < LOOKAHEAD:
            continue
        x, y = p[0] - position[0], p[1] - position[1]
        dx, dy = q[0] - p[0], q[1] - p[1]
        a, b, c = dx*dx + dy*dy, x*dx + y*dy, x*x + y*y - LOOKAHEAD**2
        if a == 0:
            continue
        t = (-b + sqrt(max(0.0, b*b - a*c))) / a
        aim = (p[0] + t*dx, p[1] + t*dy)
        break
    return atan2(aim[1] - position[1], aim[0] - position[0])
