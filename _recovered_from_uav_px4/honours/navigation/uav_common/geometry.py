"""Pure-math geometry helpers (stdlib only). Frame: local NED, x = North, y = East, z = Down.

Points are tuples (x, y) or (x, y, z). Angles are radians; yaw 0 = North, positive clockwise.
"""
import math


def wrap_pi(angle: float) -> float:
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def dist_h(a, b) -> float:
    """Horizontal (x, y) distance between two points."""
    return math.hypot(b[0] - a[0], b[1] - a[1])


def bearing(a, b) -> float:
    """Bearing from a to b as a PX4-convention yaw (0 = North, clockwise positive)."""
    return math.atan2(b[1] - a[1], b[0] - a[0])


def cross_track(p, a, b) -> float:
    """Signed horizontal distance of p from the line a->b. Positive = right of the direction of travel.

    If a and b coincide the line is undefined and the (unsigned) distance to a is returned.
    """
    abx, aby = b[0] - a[0], b[1] - a[1]
    n = math.hypot(abx, aby)
    if n < 1e-6:
        return dist_h(p, a)
    apx, apy = p[0] - a[0], p[1] - a[1]
    return (abx * apy - aby * apx) / n


def reached(p, wp, radius_h: float, radius_v: float) -> bool:
    """True if p (x, y, z) is within radius_h horizontally and radius_v vertically of wp."""
    return dist_h(p, wp) <= radius_h and abs(p[2] - wp[2]) <= radius_v
