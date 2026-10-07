# Known-pose LaserScan mapper (known-pose mapping, not SLAM)

ROS-independent core that integrates LaserScans into one fixed-frame grid,
given a supplied pose for each scan. Poses are assumed correct (ground truth);

## Files
- grid.py: Grid, MapConfig, Scan, pose2d, world_to_cell, bresenham, update, to_occupancy_data
- fixtures.py: hand-computed wall fixtures (WALL_FIXTURES, make_fixture_scan)
- test_grid.py: pytest tests (run with `pytest -v`)

## Grid conventions
- Resolution 0.1 m/cell, origin (0, 0), 100 x 100 cells (covers 0..10 m in x and y).
- Origin is the map-frame position of the corner of cell (0, 0)
- logodds[row (y), col(x)]: probabilities of obstacle - has clamps
- Log-odds 0 = unknown, positive = occupied, negative = free.
- Export is row-major: index = row * width + col to match nav_msgs/OccupancyGrid
- boolean `observed` array records which cells any ray has touched

## Transforms
- Poses are 3x3 homogeneous 2D matrices built by pose2d(x, y, yaw).
- T_map_from_lidar = T_map_from_body @ T_body_from_lidar.
- The ray origin is the translation column of T_map_from_lidar (T[0, 2], T[1, 2]).

## Update rules (config values in MapConfig)
- NaN or range < range_min: ignored
- Finite and range < range_max: HIT. Cells before the endpoint get l_free = -0.4; endpoint cell gets l_occ = +0.9. - should be tuned
- inf or range >= range_max: NO RETURN. clear_on_max_range = True: ray cleared out to range_max/no endpoint; False = beam ignored.
- Within one scan, all free updates are applied before all occupied updates
- Rays that leave the grid still mark their in-bounds cells.
- If the sensor origin is off the map, the scan is skipped - unimplemented
- Ray traversal: integer Bresenham between the origin cell and the endpoint cell.

## Export
- to_occupancy_data(grid) returns a flat list: round(100 * sigmoid(logodds)) or  -1 for never-observed cells
- A cell crossed by one free ray exports as about 40 and a single hit as about 71.
  Free cells only approach 0 after repeated observations. occ_threshold (0.5) is
  the classification cutoff for consumers that want occupied/free/unknown.

////////////

## Tests and what they prove
- world_to_cell / bresenham: small hand-computed cases (horizontal, vertical,
  diagonal, steep, shallow, reversed, single cell).
- Wall fixtures (two poses, both with a 0.5 m lidar offset, one rotated 90 deg):
  expected lidar position and wall location are written in fixtures.py by hand.
  Occupied cells land within one grid cell of the wall; cells in front are free;
  cells behind the wall stay unknown.
- No-return beam: clears cells, marks no occupied cell.
- Export: hit, traversed and never-observed cells have the expected values.

## Determinism and delivery order (measured)
- Same inputs twice: identical (exact equality).
- Scans reordered, agreeing evidence: max log-odds difference 0.0
  (stated tolerance 1e-9), including with the clamp active (cells reached +5).
- Scans reordered, contradicting evidence (wall at y = 8 vs y = 9, 20 scans each):
  max difference 10.0 = l_max - l_min. A clamped running estimate is order
  dependent when scans disagree about a cell.
- Consequence for the ROS adapter: look up each pose by scan timestamp, never the
  latest pose, and integrate scans in timestamp order.

## Not done yet
- Step 1: input contract from the bag (scan type, range limits, frame IDs,
  sensor extrinsic, timestamps, pose topic/frame).
- Step 2: reuse decision write-up for the PR (pointcloud_to_grid projects one cloud
  at a time; GT-BBX occupancy_grid_manager.py accumulates hit scores with latest TF
  and has no ray clearing; neither does per-scan pose composition plus LaserScan
  ray clearing). Add the file and function names inspected.
- Step 5: pose interpolation at scan time, ROS adapter, processed/dropped/missing-
  transform counters, saved map metadata and config.
- Step 6: one-boat bag replay with a single clock authority, input manifest, exact
  commands. Results are labeled known-pose mapping, not SLAM.