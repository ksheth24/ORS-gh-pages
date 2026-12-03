import numpy as np
import pytest
from coop_slam_mapping.pose_interpolation import interpolate_pose

STAMPS = [10.0, 10.5, 11.0]
POSES = [(0.0, 0.0, 0.0), (1.0, 2.0, 0.5), (3.0, 2.0, 0.5)]


def test_interp_midpoint():
    assert interpolate_pose(STAMPS, POSES, 10.25) == pytest.approx((0.5, 1.0, 0.25))


def test_interp_exact_sample():
    assert interpolate_pose(STAMPS, POSES, 10.5) == pytest.approx((1.0, 2.0, 0.5))


def test_interp_last_sample():
    assert interpolate_pose(STAMPS, POSES, 11.0) == pytest.approx((3.0, 2.0, 0.5))


def test_interp_outside_returns_none():
    assert interpolate_pose(STAMPS, POSES, 9.99) is None
    assert interpolate_pose(STAMPS, POSES, 11.01) is None


def test_interp_yaw_wraps_shortest_way():
    # 179 deg -> -179 deg is a 2 deg turn through 180, so halfway is 180 deg
    a, b = np.deg2rad(179), np.deg2rad(-179)
    x, y, yaw = interpolate_pose([0.0, 1.0], [(0, 0, a), (0, 0, b)], 0.5)
    assert np.cos(yaw) == pytest.approx(-1.0)   # compare cos/sin: 180 and -180 are the same direction
    assert np.sin(yaw) == pytest.approx(0.0, abs=1e-9)