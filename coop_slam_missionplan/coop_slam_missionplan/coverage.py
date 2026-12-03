"""ROS-independent zigzag (boustrophedon / lawnmower) waypoint generation.

An area is a rectangle (x_min, x_max, y_min, y_max) in the boat's odometry
frame, in metres. Lanes run along `axis` ('x' or 'y') and are `lane_spacing`
apart; the boat alternates direction on each lane.
"""
import math

CORNERS = ('min_min', 'min_max', 'max_min', 'max_max')  # (x side)_(y side)


def lane_positions(low, high, spacing):
    """Evenly spaced lane coordinates from low to high, no gap wider than spacing."""
    if high < low:
        raise ValueError('area max must be >= min')
    if spacing <= 0:
        raise ValueError('lane_spacing must be > 0')
    n = max(1, math.ceil((high - low) / spacing - 1e-9)) + 1
    if high == low:
        return [low]
    step = (high - low) / (n - 1)
    return [low + i * step for i in range(n)]


def lawnmower(x_min, x_max, y_min, y_max, lane_spacing, axis='x', start_corner='min_min'):
    """Waypoints [(x, y), ...] covering the rectangle in a zigzag.

    axis='x': lanes are horizontal lines (constant y), boat drives along x.
    start_corner picks where the first lane begins, e.g. 'max_max' starts at
    (x_max, y_max). Lanes are stepped away from that corner.
    """
    if start_corner not in CORNERS:
        raise ValueError(f'start_corner must be one of {CORNERS}')
    if axis not in ('x', 'y'):
        raise ValueError("axis must be 'x' or 'y'")
    x_side, y_side = start_corner.split('_')

    if axis == 'x':
        lanes = lane_positions(y_min, y_max, lane_spacing)
        if y_side == 'max':
            lanes.reverse()
        a, b = (x_min, x_max) if x_side == 'min' else (x_max, x_min)
        points = []
        for i, y in enumerate(lanes):
            start, end = (a, b) if i % 2 == 0 else (b, a)
            points += [(start, y), (end, y)]
    else:
        lanes = lane_positions(x_min, x_max, lane_spacing)
        if x_side == 'max':
            lanes.reverse()
        a, b = (y_min, y_max) if y_side == 'min' else (y_max, y_min)
        points = []
        for i, x in enumerate(lanes):
            start, end = (a, b) if i % 2 == 0 else (b, a)
            points += [(x, start), (x, end)]
    return points


def split_area(x_min, x_max, y_min, y_max, axis='x'):
    """Split a rectangle into two halves across the lanes (one per boat).

    With lanes along x, the split is at the middle y, so each boat sweeps
    full-length lanes in its own half and the boats never cross.
    """
    if axis == 'x':
        mid = (y_min + y_max) / 2.0
        return (x_min, x_max, y_min, mid), (x_min, x_max, mid, y_max)
    mid = (x_min + x_max) / 2.0
    return (x_min, mid, y_min, y_max), (mid, x_max, y_min, y_max)


def path_length(points, start=None):
    pts = ([start] if start else []) + list(points)
    return sum(math.dist(p, q) for p, q in zip(pts, pts[1:]))
