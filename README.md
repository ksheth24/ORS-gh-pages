# Cooperative mapping with two Stingers

Follow the [Stinger `multi-vehicle` README](https://github.com/gt-marine-robotics-group/stinger-software/blob/multi-vehicle/README.md) for container setup and simulation commands.

For physical tug access, follow the [remote development README](docs/remote-development/README.md) for power, Ethernet, Tailscale, and SSH setup.

## Project branches

Use these branches for this project. **`multi-vehicle` is the project's main Stinger branch.**

| Repository | Project branch | Purpose |
| --- | --- | --- |
| [Stinger](https://github.com/gt-marine-robotics-group/stinger-software/tree/multi-vehicle) | `multi-vehicle` | Vehicle description, sensors, control, and localization. |
| [Lyoko](https://github.gatech.edu/ASDL-Robotics/lyoko/tree/stinger-support) | `stinger-support` | Shared-world fleet simulation and the two-Stinger experiment. |
| [coop-slam](https://github.gatech.edu/ASDL-Robotics/coop-slam/tree/main) | `main` | Mapping, recording, evaluation, and project documentation. |

[Qix](https://github.gatech.edu/ASDL-Robotics/qix) provides the ROS 2 Jazzy container. Stinger's `qixstack.toml` selects Lyoko's `stinger-support` and coop-slam's `main` dependencies. Verify those branches in the checkouts actually mounted into your container; a separate clone under `~/mrg` may not be the Qix-managed checkout.

The coordinated per-boat startup changes are under review in Stinger's [`per_boat_startup` → `multi-vehicle` PR #14](https://github.com/gt-marine-robotics-group/stinger-software/pull/14) and Lyoko's [`experiment_configuration` → `stinger-support` PR #78](https://github.gatech.edu/ASDL-Robotics/lyoko/pull/78). These are feature branches for the review; the project branches above remain the integration targets. Run the combined Lyoko flow after both changes are integrated and validated together.

Hardware bringup is a separate review in Stinger's [`hardware-launch` PR #15](https://github.com/gt-marine-robotics-group/stinger-software/pull/15).

## Switching from ros-tutorial

Install the updated Stinger container instead of continuing in `ros-tutorial`. Before reinstalling, save/push changes in Qix-managed checkouts: `--reinstall` recreates the Stinger stack directory.

```sh
cd ~/mrg/stinger/stinger-software
git switch multi-vehicle
qix stack install . --reinstall
qix stack enter stinger-software
```

Retain your working GPU/noVNC flags. Inside the new container, install ROS dependencies:

```sh
cd ~/colcon_ws
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro "$ROS_DISTRO" -r -y
```

Then build and follow the standalone multi-boat flow in the [Stinger README](https://github.com/gt-marine-robotics-group/stinger-software/blob/multi-vehicle/README.md). The Lyoko experiment is a separate flow; do not run both world launches together.

## Known-pose mapping baseline (Python)

Builds a laser occupancy grid from LaserScans and **supplied** poses (Gazebo
ground truth). This is known-pose mapping, not SLAM: it tests scan handling and
map construction independently of localization. Algorithm notes and measured
determinism results: [coop_slam_mapping/NOTES.md](coop_slam_mapping/NOTES.md).
Step-by-step container, build, and run instructions: [coop_slam_mapping/README.md](coop_slam_mapping/README.md).

### Input/output contract

The "Observed" column comes from a live single-boat run of `vehicle_sim.launch.py`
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
ros2 launch coop_slam_bringup mapping.launch.py backend:=python save_prefix:=$HOME/bags/maps/live_01
```

RViz: Fixed Frame `map`, Map `/baseline/map` (Durability: Transient Local),
LaserScan `/stinger/laser/scan` (Reliability: Best Effort). Save at any time with
`ros2 service call /python_grid/save_map std_srvs/srv/Trigger`; Ctrl-C also saves
when `save_prefix` is set.

## Multiple boats

Start one mapper per boat (sim ground truth; boats share one world frame):
Change your save_dir to whatever path you save your maps to

    ros2 launch coop_slam_bringup shared_python_mapping.launch.py save_dir:=$HOME/...

Each boat publishes `/baseline/<boat>/map`. The launch also starts `map_merger`, which adds the boats' maps
together and publishes the shared map on `/baseline/combined/map` while running (turn it off with `merge:=false`).
On Ctrl-C, `save_dir` gets `stinger.*`, `stinger2.*` and `combined.*` (`.pgm/.yaml/_manifest.json/_scores.npz`).

The live shared map works from the published 0–100 maps, so it's slightly rounded. Optional: for an exact
combined map, add the saved scores cell by cell:

    ros2 run coop_slam_mapping merge_maps ~/bags/maps/two_boat/stinger ~/bags/maps/two_boat/stinger2 -o ~/bags/maps/two_boat/combined_exact

`tilt_filter` (toggle in `python_grid.yaml`) uses the boat's 3D pose to drop lidar hits on the water and to clear
only where the beam was low enough to see a buoy. It needs a real roll/pitch, so leave it off on hardware until the
EKF gives 3D orientation.