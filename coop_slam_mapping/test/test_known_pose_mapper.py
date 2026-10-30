import json

import numpy as np
import pytest
from coop_slam_mapping.grid import Grid, MapConfig, pose2d
from coop_slam_mapping.fixture import WALL_FIXTURES, BODY_FROM_LIDAR, make_fixture_scan
from coop_slam_mapping.known_pose_mapper import KnownPoseMapper, planar, yaw_from_quaternion
from coop_slam_mapping.replay import run
from coop_slam_mapping.save_map import save_map


def new_grid():
    return Grid(resolution=0.1, origin_x=0.0, origin_y=0.0, width=100, height=100)


def static_extrinsic(frame_id, stamp):
    return pose2d(*BODY_FROM_LIDAR)


def no_extrinsic(frame_id, stamp):
    return None


def make_mapper(lookup=static_extrinsic, timeout=1.0):
    return KnownPoseMapper(new_grid(), MapConfig(), lookup, pose_timeout=timeout)


def test_yaw_from_quaternion():
    for yaw in (0.0, np.pi / 2, -2.5, np.pi):
        q = (0.0, 0.0, np.sin(yaw / 2), np.cos(yaw / 2))
        got = yaw_from_quaternion(*q)
        assert np.cos(got) == pytest.approx(np.cos(yaw)) and np.sin(got) == pytest.approx(np.sin(yaw))
    assert planar(pose2d(1.0, -2.0, 0.3)) == pytest.approx((1.0, -2.0, 0.3))


def test_scan_waits_for_newer_pose():
    fx = WALL_FIXTURES[0]
    m = make_mapper()
    m.add_pose(fx.timestamp - 0.5, *fx.boat_pose)
    m.add_scan(fx.timestamp, 'lidar', make_fixture_scan(fx))
    assert m.step(now=fx.timestamp + 0.1) == 0           # no pose after the scan yet: wait
    assert m.pending() == 1 and not m.grid.observed.any()
    m.add_pose(fx.timestamp + 0.5, *fx.boat_pose)
    assert m.step(now=fx.timestamp + 0.2) == 1
    assert m.stats.processed_scans == 1

    rows, _ = np.nonzero(m.grid.logodds > 0)              # rotated pose + lidar offset: wall within one cell
    centers = m.grid.origin_y + (rows + 0.5) * m.grid.resolution
    assert len(rows) > 0 and np.all(np.abs(centers - fx.wall_value) <= m.grid.resolution)


def test_scan_without_pose_dropped_after_timeout_not_latest_pose():
    fx = WALL_FIXTURES[0]
    m = make_mapper(timeout=1.0)
    m.add_pose(fx.timestamp - 0.5, *fx.boat_pose)
    m.add_scan(fx.timestamp, 'lidar', make_fixture_scan(fx))
    m.step(now=fx.timestamp + 1.5)
    assert m.stats.dropped_no_pose == 1 and m.stats.processed_scans == 0
    assert not m.grid.observed.any()


def test_scan_before_first_pose_counted_missing():
    fx = WALL_FIXTURES[0]
    m = make_mapper()
    m.add_pose(fx.timestamp + 1.0, *fx.boat_pose)
    m.add_pose(fx.timestamp + 2.0, *fx.boat_pose)
    m.add_scan(fx.timestamp, 'lidar', make_fixture_scan(fx))
    m.step(now=fx.timestamp + 2.0)
    assert m.stats.dropped_no_pose == 1 and not m.grid.observed.any()


def test_missing_extrinsic_counted():
    fx = WALL_FIXTURES[0]
    m = make_mapper(lookup=no_extrinsic)
    m.add_pose(fx.timestamp - 1, *fx.boat_pose)
    m.add_pose(fx.timestamp + 1, *fx.boat_pose)
    m.add_scan(fx.timestamp, 'lidar', make_fixture_scan(fx))
    m.step(now=fx.timestamp)
    assert m.stats.dropped_missing_tf == 1 and m.stats.processed_scans == 0
    assert not m.grid.observed.any()


def test_off_map_counted():
    fx = WALL_FIXTURES[0]
    m = make_mapper()
    m.add_pose(fx.timestamp - 1, -20.0, -20.0, 0.0)
    m.add_pose(fx.timestamp + 1, -20.0, -20.0, 0.0)
    m.add_scan(fx.timestamp, 'lidar', make_fixture_scan(fx))
    m.step(now=fx.timestamp)
    assert m.stats.dropped_off_map == 1


def test_late_scan_older_than_integrated_is_dropped():
    fx = WALL_FIXTURES[0]
    scan = make_fixture_scan(fx)
    m = make_mapper()
    m.add_pose(9.0, *fx.boat_pose)
    m.add_pose(12.0, *fx.boat_pose)
    m.add_scan(11.0, 'lidar', scan)
    m.step(now=11.0)
    m.add_scan(10.0, 'lidar', scan)                       # arrives after 11.0 was integrated
    m.step(now=11.1)
    assert m.stats.processed_scans == 1 and m.stats.dropped_out_of_order == 1


def moving_inputs():
    fx = WALL_FIXTURES[0]
    scan = make_fixture_scan(fx)
    stamps = [9.0, 10.0, 11.0, 12.0]
    poses = [(4.05 + (t - 9.0), 2.0, np.pi / 2) for t in stamps]   # 1 m/s along x
    scans = [(t, scan) for t in (9.5, 10.25, 10.5, 11.75)]
    return stamps, poses, scans


@pytest.mark.parametrize('reverse', [False, True])
def test_matches_offline_replay_regardless_of_arrival_order(reverse):
    stamps, poses, scans = moving_inputs()
    ref = new_grid()
    run(ref, scans, stamps, poses, BODY_FROM_LIDAR)

    m = make_mapper()
    for t, p in zip(stamps, poses):
        m.add_pose(t, *p)
    for t, s in (reversed(scans) if reverse else scans):  # all buffered before stepping
        m.add_scan(t, 'lidar', s)
    m.step(now=12.0)
    assert m.stats.processed_scans == 4
    assert np.array_equal(m.grid.observed, ref.observed)
    assert np.array_equal(m.grid.logodds, ref.logodds)


def test_flush_drops_scans_without_pose():
    stamps, poses, scans = moving_inputs()
    m = make_mapper()
    for t, p in zip(stamps[:2], poses[:2]):                # poses only up to t = 10
        m.add_pose(t, *p)
    for t, s in scans:
        m.add_scan(t, 'lidar', s)
    m.step(now=0.0, flush=True)
    assert m.stats.processed_scans == 1 and m.stats.dropped_no_pose == 3 and m.pending() == 0


def test_save_map_manifest_extra(tmp_path):
    m = make_mapper()
    prefix = str(tmp_path / 'out' / 'run')
    save_map(prefix, m.grid, m.config, m.stats, extra={'inputs': {'scan_topic': '/s'}})
    manifest = json.load(open(prefix + '_manifest.json'))
    assert manifest['inputs'] == {'scan_topic': '/s'}
    assert manifest['stats']['dropped_missing_tf'] == 0

def test_dropped_scans_do_not_change_integration_stamps():
    fx = WALL_FIXTURES[0]
    scan = make_fixture_scan(fx)

    def lookup(frame_id, stamp):
        return None if frame_id == 'bad' else static_extrinsic(frame_id, stamp)

    m = make_mapper(lookup=lookup)
    m.add_pose(9.0, -20.0, -20.0, 0.0)       # off the map until t = 10.2
    m.add_pose(10.2, -20.0, -20.0, 0.0)
    m.add_pose(10.4, *fx.boat_pose)          # on the map from t = 10.4
    m.add_pose(12.0, *fx.boat_pose)

    m.add_scan(10.0, 'lidar', scan)          # dropped: off map
    m.step(now=10.0)
    assert m.stats.dropped_off_map == 1
    assert m.first_integrated is None and m.last_integrated is None
    assert m.last_processed == 10.0          # still used for ordering

    m.add_scan(11.0, 'lidar', scan)          # integrated
    m.step(now=11.0)
    assert m.first_integrated == 11.0 and m.last_integrated == 11.0

    m.add_scan(11.5, 'bad', scan)            # dropped: missing TF
    m.step(now=11.5)
    assert m.stats.dropped_missing_tf == 1
    assert m.first_integrated == 11.0 and m.last_integrated == 11.0

    m.add_scan(10.5, 'lidar', scan)          # older than a processed scan: out of order
    m.step(now=11.6)
    assert m.stats.dropped_out_of_order == 1
    assert m.last_integrated == 11.0
