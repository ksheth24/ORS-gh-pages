import pytest
import numpy as np
from coop_slam_mapping.grid import Grid, MapConfig, Scan, pose2d, update, world_to_cell, bresenham, to_occupancy_data
from coop_slam_mapping.fixture import WallFixture, make_fixture_scan, WALL_FIXTURES, BODY_FROM_LIDAR


@pytest.fixture
def grid():
    # 0.5 m cells, origin (0, 0), 10 x 10 cells -> covers 0..5 m in x and y.
    # 0.5 is exactly representable in floating point, which keeps the
    # boundary test reliable.
    return Grid(resolution=0.5, origin_x=0.0, origin_y=0.0, width=10, height=10)

# ---------- world_to_cell ----------

def test_point_inside(grid):
    # x=1.2 -> col 2, y=0.7 -> row 1
    assert world_to_cell(grid, 1.2, 0.7) == (2, 1)

def test_point_on_boundary(grid):
    # x=1.0 is exactly the edge between col 1 and col 2; floor puts it in col 2
    assert world_to_cell(grid, 1.0, 0.5) == (2, 1)

def test_point_outside(grid):
    assert world_to_cell(grid, -0.1, 1.0) is None   # left of the grid
    assert world_to_cell(grid, 5.0, 1.0) is None    # col 10 is out of range


# ---------- bresenham ----------

def test_horizontal():
    assert bresenham((0, 0), (3, 0)) == [(0, 0), (1, 0), (2, 0), (3, 0)]

def test_vertical():
    assert bresenham((0, 0), (0, 3)) == [(0, 0), (0, 1), (0, 2), (0, 3)]

def test_diagonal():
    assert bresenham((0, 0), (3, 3)) == [(0, 0), (1, 1), (2, 2), (3, 3)]

def test_steep_slope():
    assert bresenham((3, 4), (5, 12)) == [(3, 4), (3,5), (3,6), (4,7), (4, 8), (4,9), (4,10), (5,11), (5, 12)]

def test_reversed():
    # same line walked backwards: start and end swap
    assert bresenham((3, 0), (0, 0)) == [(3, 0), (2, 0), (1, 0), (0, 0)]

def test_shallow_slope():
    # hand-traced earlier: the y value bumps up at steps 2 and 4
    assert bresenham((0, 0), (5, 2)) == [(0, 0), (1, 0), (2, 1), (3, 1), (4, 2), (5, 2)]

def test_single_cell():
    # start == end: just that one cell
    assert bresenham((4, 4), (4, 4)) == [(4, 4)]

####################################################################################################################

def test_wall_rotated_boat_with_lidar_offset():
    #   boat at (5.05, 2.0), yaw 90 deg; lidar offset (0.5, 0) on the body
    #   -> lidar at (5.05, 2.0) + R(90)*(0.5, 0) = (5.05, 2.5), facing map +y
    #   wall is the line y = 8, so beam at angle t hits at r = 5.5 / cos(t)
    grid = Grid(resolution=0.1, origin_x=0.0, origin_y=0.0, width=100, height=100)
    T = pose2d(5.05, 2.0, np.pi / 2) @ pose2d(0.5, 0.0, 0.0)

    angles = np.deg2rad(np.arange(-30, 31, 1.0))
    scan = Scan(angle_min=angles[0], angle_increment=np.deg2rad(1.0),
                range_min=0.1, range_max=10.0, ranges=5.5 / np.cos(angles))
    update(grid, scan, T)

    rows, cols = np.nonzero(grid.logodds > 0)            # occupied cells
    assert len(rows) > 0
    center_y = grid.origin_y + (rows + 0.5) * grid.resolution
    assert np.all(np.abs(center_y - 8.0) <= grid.resolution)   # wall within one cell

    assert grid.logodds[50, 50] < 0       # [row, col] -> (x~5.05, y~5.05): on the center ray, free
    assert not grid.observed[90, 50]      # behind the wall (y~9): never observed -> unknown


def test_no_return_clears_but_marks_nothing():
    grid = Grid(resolution=0.1, origin_x=0.0, origin_y=0.0, width=100, height=100)
    T = pose2d(5.05, 2.0, np.pi / 2)                     # facing +y
    scan = Scan(0.0, 0.0, 0.1, 5.0, np.array([np.inf]))  # one beam, no return
    update(grid, scan, T)
    assert not (grid.logodds > 0).any()   # no occupied cells
    assert grid.logodds[30, 50] < 0       # y~3.05 is along the ray: free

def build_map(pairs):
    """Integrate a list of (scan, T) pairs, in the given order, into a fresh grid."""
    g = Grid(resolution=0.1, origin_x=0.0, origin_y=0.0, width=100, height=100)
    for scan, T in pairs:
        update(g, scan, T)
    return g

TOL =1e-9

def make_wall_pairs():
    # Three different boat poses all looking at the wall y = 8 (hand-computed ranges).
    angles = np.deg2rad(np.arange(-20, 21, 1.0))
    pairs = []
    for bx in (3.05, 5.05, 7.05):
        T = pose2d(bx, 2.0, np.pi / 2) @ pose2d(0.5, 0.0, 0.0)   # lidar at (bx, 2.5)
        ranges = 5.5 / np.cos(angles)                             # wall 5.5 m ahead
        pairs.append((Scan(angles[0], np.deg2rad(1.0), 0.1, 10.0, ranges), T))
    return pairs


def test_same_inputs_twice_identical():
    a = build_map(make_wall_pairs())
    b = build_map(make_wall_pairs())
    assert np.array_equal(a.logodds, b.logodds)
    assert np.array_equal(a.observed, b.observed)


def test_delivery_order_does_not_move_map():
    pairs = make_wall_pairs()
    a = build_map(pairs)
    b = build_map(list(reversed(pairs)))
    assert np.array_equal(a.observed, b.observed)        # same cells known: exact
    print("max logodds diff:", np.abs(a.logodds - b.logodds).max())
    assert np.allclose(a.logodds, b.logodds, atol=TOL)   # TOL: you choose, see below

def make_saturating_pairs():
    pairs = make_wall_pairs()
    # repeat the first pose 20 times, then the other two once each
    return [pairs[0]] * 20 + pairs[1:]

def test_order_with_clamp_active():
    pairs = make_saturating_pairs()
    a = build_map(pairs)
    b = build_map(list(reversed(pairs)))
    print("max logodds diff (clamped):", np.abs(a.logodds - b.logodds).max())
    assert np.array_equal(a.observed, b.observed)
    assert np.allclose(a.logodds, b.logodds, atol=TOL)   # placeholder: set from the printed number
    assert a.logodds.max() == 5.0

def test_order_with_conflicting_evidence():
    angles = np.deg2rad(np.arange(-20, 21, 1.0))
    T = pose2d(5.05, 2.0, np.pi / 2) @ pose2d(0.5, 0.0, 0.0)   # lidar at (5.05, 2.5)
    near = Scan(angles[0], np.deg2rad(1.0), 0.1, 10.0, 5.5 / np.cos(angles))   # wall at y = 8
    far = Scan(angles[0], np.deg2rad(1.0), 0.1, 10.0, 6.5 / np.cos(angles))    # wall at y = 9
    pairs = [(near, T)] * 20 + [(far, T)] * 20
    a = build_map(pairs)
    b = build_map(list(reversed(pairs)))
    print("max logodds diff (conflict):", np.abs(a.logodds - b.logodds).max())
    diff = np.abs(a.logodds - b.logodds).max()
    assert 0 < diff <= MapConfig().l_max - MapConfig().l_min


#### fixture checking
@pytest.mark.parametrize("fx", WALL_FIXTURES, ids=lambda f: f.name)
def test_wall_fixture(fx):
    T = pose2d(*fx.boat_pose) @ pose2d(*BODY_FROM_LIDAR)
    assert T[0, 2] == pytest.approx(fx.expected_lidar_xy[0])
    assert T[1, 2] == pytest.approx(fx.expected_lidar_xy[1])

    grid = Grid(resolution=0.1, origin_x=0.0, origin_y=0.0, width=100, height=100)
    update(grid, make_fixture_scan(fx), T)

    rows, cols = np.nonzero(grid.logodds > 0)
    assert len(rows) > 0
    if fx.wall_axis == "y":
        centers = grid.origin_y + (rows + 0.5) * grid.resolution
    else:
        centers = grid.origin_x + (cols + 0.5) * grid.resolution
    assert np.all(np.abs(centers - fx.wall_value) <= grid.resolution)

## to occupancy grid checking
def test_export_hit_free_unknown():
    grid = Grid(resolution=0.1, origin_x=0.0, origin_y=0.0, width=100, height=100)
    T = pose2d(5.05, 2.03, np.pi / 2) @ pose2d(0.5, 0.0, 0.0)   # lidar (5.05, 2.53), faces +y
    scan = Scan(0.0, 0.0, 0.1, 10.0, np.array([3.02]))          # one beam straight ahead
    update(grid, scan, T)
    data = to_occupancy_data(grid)

    assert len(data) == 100 * 100
    assert data[55 * 100 + 50] == 71      # endpoint: 1/(1+e^-0.9) ~ 0.71
    assert data[40 * 100 + 50] == 40      # traversed: 1/(1+e^0.4) ~ 0.40
    assert data[0] == -1                  # corner never seen
    assert data[70 * 100 + 50] == -1      # beyond the endpoint: never seen
    assert data.count(-1) == 100 * 100 - 31   # rows 25..55 in col 50 are the only observed cells