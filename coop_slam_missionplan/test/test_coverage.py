import pytest

from coop_slam_missionplan.coverage import lane_positions, lawnmower, path_length, split_area


def test_lane_positions_cover_both_edges_without_big_gaps():
    lanes = lane_positions(-2.0, 5.0, 2.5)
    assert lanes[0] == -2.0 and lanes[-1] == pytest.approx(5.0)
    gaps = [b - a for a, b in zip(lanes, lanes[1:])]
    assert max(gaps) <= 2.5 + 1e-9


def test_lawnmower_alternates_direction():
    wps = lawnmower(0, 10, 0, 4, 2, axis='x', start_corner='min_min')
    assert wps[:4] == [(0, 0), (10, 0), (10, 2), (0, 2)]
    assert wps[-1] == (10, 4)


def test_opposite_corners_start_where_asked():
    assert lawnmower(0, 10, 0, 4, 2, start_corner='max_max')[0] == (10, 4)
    assert lawnmower(0, 10, 0, 4, 2, axis='y', start_corner='max_min')[0] == (10, 0)


def test_split_gives_non_overlapping_halves():
    a, b = split_area(0, 10, 0, 8, axis='x')
    assert a == (0, 10, 0, 4) and b == (0, 10, 4, 8)


def test_path_length():
    assert path_length([(0, 0), (3, 4)]) == pytest.approx(5.0)


def test_bad_inputs_raise():
    with pytest.raises(ValueError):
        lawnmower(0, 10, 0, 4, 0)
    with pytest.raises(ValueError):
        lawnmower(0, 10, 0, 4, 2, start_corner='top_left')
