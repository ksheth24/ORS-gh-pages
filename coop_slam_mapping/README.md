# coop_slam_mapping: known-pose LaserScan mapper

`python_grid` builds a 2D occupancy grid from Stinger's `LaserScan` and
Gazebo ground-truth poses. Poses are supplied, not estimated: this is
**known-pose mapping, not SLAM**. Algorithm details and test results are in
[NOTES.md](NOTES.md); the input contract and recorded runs are in the
top-level [README](../README.md#known-pose-mapping-baseline-python).

| Topic | Type | Direction |
| --- | --- | --- |
| `/stinger/laser/scan` | `sensor_msgs/LaserScan` | in |
| `/ground_truth/stinger/odometry` | `nav_msgs/Odometry` | in |
| TF `base_link` ← `lidar` (from `robot_state_publisher`) | TF | in |
| `/baseline/map` | `nav_msgs/OccupancyGrid`, frame `map`, transient local | out |
| TF `map` → `base_link` (ground truth, when `publish_gt_tf: true`) | TF | out |
| `/python_grid/save_map` | `std_srvs/Trigger` | service |

Parameters live in
[`coop_slam_bringup/config/python_grid.yaml`](../coop_slam_bringup/config/python_grid.yaml).

## Files

| File | Purpose |
| --- | --- |
| `grid.py` | Grid, log-odds update with Bresenham ray clearing, `OccupancyGrid` export |
| `pose_interpolation.py` | Pose at a scan's timestamp from timestamped samples |
| `replay.py` | Offline replay loop and drop counters (`RunData`) |
| `known_pose_mapper.py` | Orders scans by timestamp and waits for a pose newer than each scan |
| `save_map.py` | Writes `.pgm` + `.yaml` (map_server format) + `_manifest.json` |
| `fixture.py` | Hand-computed wall fixtures used by the tests |
| `python_grid.py` | ROS 2 node |

## 1. Unit tests (no ROS needed)

On any machine with Python 3.10+ and `numpy` and `pytest`:

```sh
cd coop_slam_mapping
python3 -m pytest -v test
```

Expected: 39 passed.

## 2. Container setup (one time)

** from when I was testing, the stinger-software qix stack needs two local additions to `stinger-software/qixstack.toml`.

- Gazebo, under `[system.apt] dependencies`. Without these,
  `vehicle_sim.launch.py` fails with `package 'ros_gz_sim' not found`:
  ```toml
  "ros-jazzy-ros-gz-sim",
  "ros-jazzy-ros-gz-bridge",
  "ros-jazzy-rviz2",
  ```
- A mount of coop-slam , so the container builds your local,
  uncommitted code. Change `source` to your path:
  ```toml
  { source="$HOME/.../coop-slam", target="/home/stinger-software/colcon_ws/src/coop-slam" }
  ```

Then, on the host, stop any old container before reinstalling. 

```sh
qix stack install . --reinstall --novnc
```



## 3. Build (inside the container, once per new container)

```sh
qix stack enter stinger-software
cd ~/colcon_ws
ls src # must list coop-slam and stinger-software
rosdep update
rosdep install --from-paths src/stinger-software src/coop-slam --ignore-src --rosdistro "$ROS_DISTRO" -r -y
colcon build --symlink-install --packages-up-to stinger_bringup stinger_sim stinger_description stinger_controller coop_slam_bringup
```
The `rosdep`/`--packages-up-to` commands skip them; a full build takes over an hour.

## 4. Every terminal

Each terminal must enter the container and set up its environment. Every
terminal must use the **same** `ROS_DOMAIN_ID`; otherwise the nodes
can't communicate.

```sh
qix stack enter stinger-software
cd ~/colcon_ws && source install/setup.bash && export ROS_DOMAIN_ID=41
```

## 5. Run live

Terminal 1, simulation (single boat, `default.world`):

```sh
ros2 launch stinger_bringup vehicle_sim.launch.py
```

Terminal 2, check the inputs, then start the mapper:

```sh
ros2 launch coop_slam_bringup mapping.launch.py backend:=python save_prefix:=$HOME/bags/maps/live_01
```

Every 5 s the mapper logs:

```
processed N | missing_pose 0 | missing_tf 0 | off_map 0 | frame_mismatch 0 | out_of_order 0 | pending 0
```

| Counter | Meaning |
| --- | --- |
| `processed` | scans integrated into the map; should rise ~10 per simulated second |
| `missing_pose` | no ground-truth pose around the scan time; scan dropped, never replaced by the latest pose |
| `missing_tf` | `base_link` ← `lidar` not available at the scan time; a few at startup are normal |
| `off_map` | lidar outside the grid bounds |
| `frame_mismatch` | scan frame differs from `lidar_frame` (only when that parameter is set) |
| `out_of_order` | scan older than one already integrated |

Gazebo runs at about 0.3× real time in Docker on macOS (scan stamps 0.1 s apart
in sim time, about 3 Hz wall time). The mapper uses sim time, so that's fine.

Terminal 3, RViz:

```sh
rviz2 --ros-args -p use_sim_time:=true
```

- Fixed Frame: `map`. This frame exists only while the mapper runs.
- Add → Map, topic `/baseline/map`, Durability Policy **Transient Local**.
- Add → LaserScan, topic `/stinger/laser/scan`, Reliability Policy **Best Effort**.

Expected with the boat at spawn: a white disc of radius 12 m (the lidar range)
around the boat. The five `default.world` buoys appear as black cells at
(3, 1), (3, −1), (6, 0.25), (7, −2) and (10, 0). Everything never seen stays
unknown.

### Save

Ctrl-C the mapper, or save while it runs:

```sh
ros2 service call /python_grid/save_map std_srvs/srv/Trigger
```

Both write `<save_prefix>.pgm`, `.yaml` and `_manifest.json`. `~/bags` in the
container is `~/bags` on the host. The manifest records the observed frames,
scan limits, stamps and counters.

