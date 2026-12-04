from coop_slam_missionplan.path_guidance import cross_track_error, los_aim_point


def test_los_aim_point_pulls_back_to_line():
    # boat 1 m left of the lane (0,0)->(10,0), at x=3; aim 2 m ahead on the line
    ax, ay = los_aim_point(3, 1, (0, 0), (10, 0), 2.0)
    assert (ax, ay) == (5.0, 0.0)


def test_cross_track_error_signed_distance():
    assert cross_track_error(3, 1, (0, 0), (10, 0)) == 1.0          # left of line = positive
    assert cross_track_error(3, -2, (0, 0), (10, 0)) == -2.0        # right of line = negative


def test_los_aim_point_clamps_at_goal():
    assert los_aim_point(9.5, 0, (0, 0), (10, 0), 2.0) == (10.0, 0.0)


def test_los_aim_point_degenerate_segment_returns_goal():
    assert los_aim_point(1, 1, (5, 5), (5, 5), 2.0) == (5, 5)
