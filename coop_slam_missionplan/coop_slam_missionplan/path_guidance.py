"""ROS-independent path guidance: where along a lane the boat should aim.

This is planning, not control: it decides *where* to steer, and the
controller (control.compute_command) decides *how* to get there.
Plain Python so it can be unit-tested without ROS.
Conventions (ROS REP-103): x forward, y left, positions in metres.
"""
import math


def los_aim_point(x, y, start, goal, lookahead):
    """Line-of-sight guidance: a point `lookahead` metres ahead of the boat's
    projection onto the segment start->goal (clamped at the goal).

    Steering toward it pulls the boat back onto the line, so lanes come out
    straight instead of bowing. Returns the goal itself if start == goal.
    """
    sx, sy = start
    gx, gy = goal
    seg_x, seg_y = gx - sx, gy - sy
    seg_len = math.hypot(seg_x, seg_y)
    if seg_len < 1e-6:
        return goal
    ux, uy = seg_x / seg_len, seg_y / seg_len
    along = (x - sx) * ux + (y - sy) * uy          # progress along the line
    target = min(max(along, 0.0) + lookahead, seg_len)
    return sx + ux * target, sy + uy * target


def cross_track_error(x, y, start, goal):
    """Signed distance from the line start->goal (positive = left of it)."""
    sx, sy = start
    gx, gy = goal
    seg_len = math.hypot(gx - sx, gy - sy)
    if seg_len < 1e-6:
        return 0.0
    return ((gx - sx) * (y - sy) - (gy - sy) * (x - sx)) / seg_len
