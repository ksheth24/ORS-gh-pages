import numpy as np
import pytest
from coop_slam_mapping.grid import Grid, update
from coop_slam_mapping.fixture import WALL_FIXTURES, BODY_FROM_LIDAR, make_fixture_scan
from coop_slam_mapping.replay import run


def new_grid():
    return Grid(resolution=0.1, origin_x=0.0, origin_y=0.0, width=100, height=100)


def test_replay_wall_matches_direct_update():
    fx = WALL_FIXTURES[0]                                   # wall y = 8, boat yaw 90
    scan = make_fixture_scan(fx)
    # two pose samples bracketing the scan stamp, boat not moving
    stamps = [fx.timestamp - 1.0, fx.timestamp + 1.0]
    poses = [fx.boat_pose, fx.boat_pose]
    g = new_grid()
    stats = run(g, [(fx.timestamp, scan)], stamps, poses, BODY_FROM_LIDAR)
    assert stats.processed_scans == 1 and stats.dropped_no_pose == 0

    rows, cols = np.nonzero(g.logodds > 0)
    centers = g.origin_y + (rows + 0.5) * g.resolution
    assert len(rows) > 0
    assert np.all(np.abs(centers - fx.wall_value) <= g.resolution)


def test_replay_drops_scan_outside_pose_buffer():
    fx = WALL_FIXTURES[0]
    scan = make_fixture_scan(fx)
    g = new_grid()
    stamps = [0.0, 1.0]                                      # scan stamp 10.0 is after the buffer
    stats = run(g, [(fx.timestamp, scan)], stamps, [fx.boat_pose] * 2, BODY_FROM_LIDAR)
    assert stats.processed_scans == 0 and stats.dropped_no_pose == 1
    assert not g.observed.any()                              # nothing was mapped


def test_replay_input_order_does_not_matter():
    fx = WALL_FIXTURES[0]
    scan = make_fixture_scan(fx)
    stamps = [9.0, 12.0]
    # boat moves 3 m in x over 3 s: x = 5.05 at t=9, 8.05 at t=12 (1 m/s)
    poses = [(4.05, 2.0, np.pi / 2), (7.05, 2.0, np.pi / 2)]
    scans = [(10.0, scan), (11.0, scan)]
    g1, g2 = new_grid(), new_grid()
    run(g1, scans, stamps, poses, BODY_FROM_LIDAR)
    run(g2, list(reversed(scans)), stamps, poses, BODY_FROM_LIDAR)
    assert np.array_equal(g1.observed, g2.observed)
    assert np.allclose(g1.logodds, g2.logodds, atol=1e-9)