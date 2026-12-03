"""Pure math for the simple relative mission (no ROS imports, unit-testable)."""
import math


def wrap(a):
    """Wrap an angle to [-pi, pi)."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def legs_to_waypoints(legs, x0, y0, yaw0):
    """Convert relative waypoints to odom-frame waypoints.

    legs: flat list [fwd1, left1, fwd2, left2, ...]. Each pair is a point in the
    boat's body frame *at the moment the mission starts* (x = forward, y = left),
    measured from the start position. Not incremental: [10,0, 10,5] means
    "10 m ahead", then "10 m ahead and 5 m to the left".
    """
    if len(legs) % 2 != 0:
        raise ValueError('legs must have an even number of values (fwd, left pairs)')
    c, s = math.cos(yaw0), math.sin(yaw0)
    pts = []
    for i in range(0, len(legs), 2):
        f, l = legs[i], legs[i + 1]
        pts.append((x0 + c * f - s * l, y0 + s * f + c * l))
    return pts


def compute_cmd(x, y, yaw, wx, wy, k_yaw, max_yaw_cmd, max_surge_cmd, slow_radius):
    """Heading-P steering toward (wx, wy).

    Returns (surge_cmd, yaw_cmd, dist). Units are the lab's /cmd_vel units
    (open-loop, see README), not m/s.
    Surge fades with heading error (cos^2, zero beyond 90 deg) so the boat
    turns before it drives, and slows down inside slow_radius.
    """
    dx, dy = wx - x, wy - y
    dist = math.hypot(dx, dy)
    err = wrap(math.atan2(dy, dx) - yaw)
    yaw_cmd = max(-max_yaw_cmd, min(max_yaw_cmd, k_yaw * err))
    align = max(0.0, math.cos(err)) ** 2
    surge_cmd = max_surge_cmd * align * min(1.0, dist / slow_radius)
    return surge_cmd, yaw_cmd, dist


def spread(points):
    """Max distance of any point from the mean (m). Used to check GPS has settled."""
    if not points:
        return float('inf')
    mx = sum(p[0] for p in points) / len(points)
    my = sum(p[1] for p in points) / len(points)
    return max(math.hypot(p[0] - mx, p[1] - my) for p in points)


def mean_pose(poses):
    """Mean of (x, y, yaw) samples; yaw averaged on the circle."""
    n = len(poses)
    mx = sum(p[0] for p in poses) / n
    my = sum(p[1] for p in poses) / n
    myaw = math.atan2(sum(math.sin(p[2]) for p in poses), sum(math.cos(p[2]) for p in poses))
    return mx, my, myaw
