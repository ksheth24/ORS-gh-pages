import math
from coop_slam_missionplan.mission_math import (
    wrap, legs_to_waypoints, compute_cmd, spread, mean_pose)


def close(a, b, tol=1e-6):
    return abs(a - b) < tol


def test_wrap():
    assert close(wrap(3 * math.pi), -math.pi) or close(wrap(3 * math.pi), math.pi)
    assert close(wrap(0.5), 0.5)


def test_legs_facing_east():
    pts = legs_to_waypoints([10, 0, 10, 5], 0, 0, 0)
    assert close(pts[0][0], 10) and close(pts[0][1], 0)
    assert close(pts[1][0], 10) and close(pts[1][1], 5)


def test_legs_facing_north_left_is_west():
    pts = legs_to_waypoints([10, 0, 10, 5], 2, 3, math.pi / 2)
    assert close(pts[0][0], 2) and close(pts[0][1], 13)
    assert close(pts[1][0], -3) and close(pts[1][1], 13)


def test_turns_before_driving():
    s, w, d = compute_cmd(0, 0, 0, -10, 0, 20, 30, 100, 5)  # goal behind
    assert s == 0.0 and abs(w) == 30 and close(d, 10)


def test_straight_ahead_full_surge():
    s, w, _ = compute_cmd(0, 0, 0, 20, 0, 20, 30, 100, 5)
    assert close(s, 100) and close(w, 0)


def test_left_goal_turns_left():
    _, w, _ = compute_cmd(0, 0, 0, 5, 5, 20, 30, 100, 5)
    assert w > 0


def test_spread_and_mean_yaw_across_pi():
    assert close(spread([(0, 0), (2, 0)]), 1.0)
    _, _, yaw = mean_pose([(0, 0, math.pi - 0.1), (0, 0, -math.pi + 0.1)])
    assert close(abs(yaw), math.pi, 1e-6)
