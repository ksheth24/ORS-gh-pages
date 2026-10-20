# Cooperative mapping with two Stingers

Project coordination for a two-boat mapping baseline, first in Gazebo and then on physical Stinger boats.

Use the [simulation development guide](SIM_DEV_GUIDE.md) for container setup, build/run commands, and the first edit/build/run exercise.

## Repositories

| Repository | Role in this project |
| --- | --- |
| [stinger-software](https://github.com/gt-marine-robotics-group/stinger-software) | Stinger models, sensor drivers, localization, and controllers. Implement vehicle namespacing and reusable bringup changes here. |
| [coop-slam](https://github.gatech.edu/ASDL-Robotics/coop-slam) | Project coordination, experiment launch, recording, mapping, and evaluation. The starter packages below provide the development workflow. |
| [qix](https://github.gatech.edu/ASDL-Robotics/qix) | Builds the ROS development environment from the selected stack configuration. Use the existing environment and record the tested source revisions. |
| [asdl-blueboat](https://github.gatech.edu/ASDL-Robotics/asdl-blueboat) | Primary reference for namespaced vehicle descriptions, Gazebo plugins, and per-boat MAVROS configuration. Adapt its patterns to Stinger's sensors and actuators. |
| [asdl-blueboat-ext](https://github.gatech.edu/ASDL-Robotics/asdl-blueboat-ext) | Reference for passing vehicle configuration into hardware drivers and explicitly setting sensor frame IDs. |
| [gt-bbx](https://github.gatech.edu/ASDL-Robotics/gt-bbx) | Reference for application launch and occupancy-grid message construction. Its point-cloud hit-score mapper needs adaptation for Stinger laser scans and free-space mapping. |
| [Lyoko](https://github.gatech.edu/ASDL-Robotics/lyoko) | Multi-vehicle simulation orchestration. A Stinger adapter is a later integration task; it is not required for the first mapping demonstration. |
| [ROS_Tutorial](https://github.com/gt-marine-robotics-group/ROS_Tutorial) | Background exercises for ROS topics, TF, simulation, and localization. |

## Milestones

1. **Independent simulated boats:** build on the existing two-model spawn;
   separate sensor topics, frame IDs, bridges, and commands.
2. **Reproducible simulation map:** record scans and Gazebo ground-truth poses,
   build a laser occupancy grid, then compare with estimated poses and combine
   both boats' observations.
3. **Physical-boat baseline:** validate the installed sensors and pose source,
   record one boat, then align and combine recordings from two boats.

Gazebo ground-truth poses are the simulated boats' positions and orientations read directly from the simulator. They let us test the mapper before evaluating localization errors. Mapping with supplied poses is the first baseline; joint pose estimation and cross-boat loop closures are a later cooperative-SLAM task.

## Development packages

| Package | Add here |
| --- | --- |
| [coop_slam_bringup](coop_slam_bringup) | Experiment/recording launch files and YAML configuration. |
| [coop_slam_mapping](coop_slam_mapping) | Mapping nodes; `smoke.py` is the runnable starter, `python_grid.py` the known-pose mapper. |

## Build and run

Complete the guide's [container setup](SIM_DEV_GUIDE.md#container-setup-mentor). On the host:

```sh
qix stack enter stinger-software
```

Inside the container:

```sh
cd ~/colcon_ws
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro "$ROS_DISTRO" -r -y
colcon build --packages-select coop_slam_mapping coop_slam_bringup --symlink-install
source install/setup.bash
ros2 launch coop_slam_bringup development.launch.py
```

Expected: `/mapping_smoke` logs a message every two seconds. Follow the guide to edit its YAML, run Gazebo, and record/replay scans.

## Known-pose mapping baseline (Python)

Builds a laser occupancy grid from LaserScans and **supplied** poses (Gazebo
ground truth). This is known-pose mapping, not SLAM: it tests scan handling and
map construction independently of localization. Algorithm notes and measured
determinism results: [coop_slam_mapping/NOTES.md](coop_slam_mapping/NOTES.md).

### Input/output contract

Read from `stinger-software` `multi-vehicle` @ `e632f9b` source. The "Observed"
column comes from a live single-boat run of `vehicle_sim.launch.py`
(`default.world`), taken from the node's startup log and saved manifest.
A recorded bag has not been checked yet.

| Item | From source | Observed (live run) |
| --- | --- | --- |
| Scan | `/stinger/laser/scan`, `sensor_msgs/LaserScan`, 360 beams, -π..π, 10 Hz | 360 beams, `angle_min` -3.14159, increment 0.0175019 rad; stamps 0.1 s apart in sim time (about 3 Hz wall time in Docker on macOS) |
| Range limits | 0.05–12.0 m, σ = 0.027 m Gaussian noise | 0.05–12.0 m |
| Scan frame | `lidar` (`gz_frame_id`, empty `frame_prefix`) | `lidar` |
| Extrinsic | `hull_link`→`lidar` xyz (0.1, 0, 0.1), rpy 0 (URDF joint); read at scan time from TF `base_link`←`lidar` (`robot_state_publisher`) | Available at scan time once `/tf_static` arrives; the first 8 scans at startup counted as `missing_tf`, none after |
| Pose | `/ground_truth/stinger/odometry` (`/ground_truth/<model>/odometry` from `vehicle_bridge.yml.in`), `nav_msgs/Odometry` (gz `OdometryPublisher`, 3D) | `/ground_truth/stinger/odometry`; `missing_pose` 0 |
| Pose frames | header/child frame IDs to record; the pose is taken as `map`→`base_link` (model root link) | `stinger/odom` → `stinger/base_footprint`; used as `map` → `base_link` |
| Timestamps | scan and pose stamps on the Gazebo `/clock` | sim time; scans integrated in stamp order, `out_of_order` 0 |
| Output | `/baseline/map`, `nav_msgs/OccupancyGrid`, frame `map`, 0.1 m, origin (-50, -50), 1000×1000 cells (x, y ∈ [-50, 50) m), transient local | As specified; 114 scans processed, `off_map` 0 |

Each scan uses `map_from_body(stamp) @ body_from_lidar(stamp)`. The ground-truth
pose is interpolated at the scan stamp. A scan waits up to `pose_timeout` for a
pose newer than its stamp, then is dropped as `missing_pose`. A failed extrinsic
lookup is dropped as `missing_tf`. Neither falls back to the latest pose or an
assumed offset. Only x, y and yaw are used (roll, pitch and z are dropped).
Scans are integrated in timestamp order; a scan older than one already
integrated counts as `out_of_order`. The node logs processed / missing_pose /
missing_tf / off_map / frame_mismatch / out_of_order every 5 s and writes them
to the manifest.

There is no `map` frame in the Stinger sim TF tree (the EKF launch is
commented out and uses `world_frame: odom`). With `publish_gt_tf: true`, the
node broadcasts ground-truth `map`→`base_link` so RViz can display the scan.
Turn it off if anything else gives `base_link` a parent.

### Reuse decision

Neither reference meets the map contract, and neither is a runtime dependency:

- `pointcloud_to_grid` takes `PointCloud2` and projects each incoming cloud
  into newly initialized grids, copying the cloud's frame ID. It does not
  integrate scans over time, apply supplied poses, or ray-trace free space.
- GT-BBX `gtbbx_mapping/occupency_grid_manager.py` transforms `PointCloud2`
  with the latest TF and accumulates hit scores with decay and clearance
  dilation. It does not ray-trace free space or keep unseen cells unknown.
- Neither composes a per-scan timestamped pose with the sensor extrinsic and
  clears LaserScan rays. Only the grid-metadata and `OccupancyGrid`
  publication ideas were reused; Bresenham traversal follows the
  PythonRobotics lidar-to-grid example with a moving sensor origin.

### Run

Build (inside Qix, from `~/colcon_ws`), then run the core tests:

```sh
colcon build --packages-select coop_slam_mapping coop_slam_bringup --symlink-install
source install/setup.bash
colcon test --packages-select coop_slam_mapping && colcon test-result --verbose
```

Live (Terminal 1 runs Gazebo, Terminal 2 runs the mapper):

```sh
ros2 launch stinger_bringup vehicle_sim.launch.py
ros2 launch coop_slam_bringup mapping.launch.py backend:=python save_prefix:=$HOME/maps/live_01
```

RViz: Fixed Frame `map`, Map `/baseline/map` (Durability: Transient Local),
LaserScan `/stinger/laser/scan` (Reliability: Best Effort). Save at any time with
`ros2 service call /python_grid/save_map std_srvs/srv/Trigger`; Ctrl-C also saves
when `save_prefix` is set.

Record with Gazebo running, before starting the mapper so the bag holds no
mapper TF. Do not record `/clock`, because replay regenerates it:

```sh
ros2 bag record -o ~/bags/gt_map_01 /stinger/laser/scan /ground_truth/stinger/odometry /tf /tf_static
```

Replay without Gazebo:

```sh
ros2 launch coop_slam_bringup mapping.launch.py backend:=python save_prefix:=$HOME/maps/replay_01
ros2 bag play ~/bags/gt_map_01 --clock
```

Replaying the same bag twice into a fresh node must give identical `.pgm`
files and identical manifest stats.

### Results and revisions

| Run | coop-slam SHA | stinger-software SHA | Image | World | Bag | Saved map | Stats |
| --- | --- | --- | --- | --- | --- | --- | --- |
| live | uncommitted on `python_mapping` (base `8f86411`) | `e632f9b` + local `qixstack.toml` sim packages | `stinger-software:latest` (arm64, `--novnc`) | `default.world` | — | `~/bags/maps/live_01.*` | 114 processed, 8 missing_tf (startup), 0 other drops; 5/5 buoys within 0.15 m |
| replay | | | | | | | |

Saved maps live outside Git (`results/` is ignored); commit only the small
`_manifest.json` and `.yaml` if they are needed for review.

## Versions

| Component | Current target |
| --- | --- |
| Environment | ROS 2 Jazzy through the Stinger Qix stack |
| Stinger source | `multi-vehicle`, inspected at `034f8c9` |

ROS/Gazebo validation is pending. Record the tested commit SHA and container image after a successful run; a branch name is not a version pin.
