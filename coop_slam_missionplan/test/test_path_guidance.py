from coop_slam_missionplan.path_guidance import cross_track_error, los_aim_point


def test_los_aim_point_pulls_back_to_line():
    # boat 1 m left of the lane (0,0)->(10,0), at x=3; aim 2 m ahead on the line
    ax, ay = los_aim_point(3, 1, (0, 0), (10, 0), 2.0)
    assert (ax, ay) == (5.0, 0.0)
    assert cross_track_error(3, 1, (0, 0), (10, 0)) == 1.0
    assert los_aim_point(9.5, 0, (0, 0), (10, 0), 2.0) == (10.0, 0.0)  # clamped at goal


def test_degenerate_segment_returns_goal_and_zero_error():
    assert los_aim_point(1, 1, (2, 2), (2, 2), 1.0) == (2, 2)
    assert cross_track_error(1, 1, (2, 2), (2, 2)) == 0.0


def test_cross_track_error_sign():
    # right of the lane (0,0)->(10,0) is negative
    assert cross_track_error(3, -2, (0, 0), (10, 0)) == -2.0
