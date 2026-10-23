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

See the [mapping backend run and replay guide](docs/mapping_backends.md) for
Nav2 and OctoMap commands, configuration, and comparison status.

## Shared OctoMap with two Stingers

With the two-boat simulation running, open another ROS 2 Jazzy terminal in
the colcon workspace. Stop any single-boat mapping launch before starting
the shared mapper.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select coop_slam_mapping coop_slam_bringup
source install/setup.bash
ros2 launch coop_slam_bringup shared_octomap.launch.py
```

RViz displays the shared occupancy grid on `/baseline/map`. Drive each boat
past a different obstacle and check that both obstacles appear in the same
map. The launch uses each boat's ground-truth pose in the simulator's shared
world coordinates and preserves each lidar's origin when tracing rays.
It assumes the standard Stinger tug lidar mount for both boats.

### Map using each boat's EKF

Spawn `stinger` and `stinger2` with frame prefixes `stinger_` and `stinger2_`.
Use those same prefixes in their vehicle bridges and localization launches.
With both localization stacks running, launch the shared mapper with:

```bash
ros2 launch coop_slam_bringup shared_octomap.launch.py pose_source:=ekf
```

Start with both boats stationary and wait for the two `Initialized map -> ...`
messages. Each initializer matches one simulator pose to the boat's EKF TF at
the same timestamp and publishes a fixed transform from `map` to that boat's
odometry frame. From then on, OctoMap uses the EKF and the boat's lidar mount
TF for scan placement. To select simulator ground truth explicitly, run:

```bash
ros2 launch coop_slam_bringup shared_octomap.launch.py pose_source:=ground_truth
```

Ground truth is the default when `pose_source` is omitted.

EKF-mode bag replay also needs the estimated TF chain on `/tf` and
`/tf_static`, or the sensor inputs and localization nodes to regenerate it.
The ground-truth-only replay command below omits those inputs.

### Ground-truth launch inputs and replay

The defaults are `/{boat}/laser/scan` and `/ground_truth/{boat}/odometry`
for `stinger` and `stinger2`. If your simulation publishes other names, use
`stinger_scan_topic`, `stinger_odometry_topic`, `stinger2_scan_topic`, and
`stinger2_odometry_topic` launch arguments.

To test the same launch from the two-boat recording with Gazebo closed, start
the mapper, then run this from the directory containing the MCAP:

```bash
ros2 bag play -s mcap two_boat_circles_20261113_0300_0.mcap --start-paused \
  --topics /clock /stinger/laser/scan /stinger2/laser/scan \
  /ground_truth/stinger/odometry /ground_truth/stinger2/odometry
```

Press Space when RViz is ready. The shared mapper builds its transforms from
ground-truth odometry and the lidar mounts.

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
# Bagging
 
How to record a bag of the two-Stinger simulation.
 
Start the two-boat simulation first, following the multi-boat flow in the [Stinger `multi-vehicle` README](https://github.com/gt-marine-robotics-group/stinger-software/blob/multi-vehicle/README.md).
 
## Record
 
In a new terminal inside the container:
 
```sh
source ~/colcon_ws/install/setup.bash
 
ros2 bag record -o ~/bags/two_boat_$(date +%F) --topics \
  /clock /tf /tf_static \
  /stinger/laser/scan /stinger/imu/data /stinger/gps/fix /ground_truth/stinger/odometry \
  /stinger2/laser/scan /stinger2/imu/data /stinger2/imu/relative /stinger2/gps/fix /ground_truth/stinger2/odometry \
  /stinger2/thruster_port/cmd_thrust /stinger2/thruster_stbd/cmd_thrust
```
 
Stop with `Ctrl+C` before stopping the simulation.
 
Cameras, `/rosout` and `/parameter_events` are left out on purpose: the cameras are the heaviest topics and mapping does not use them.
 
## Where it is saved
 
`~/bags` in the container is the `bags/` folder of `stinger-software`, so the recording also shows up on your computer automatically.
 
## Check it
 
```sh
ros2 bag info ~/bags/<bag_name>
```
 
No topic should have 0 messages. If `/clock` is empty, the simulation was not running.
 
## Replay
 
```sh
ros2 bag play ~/bags/<bag_name>
```
 
Don't add `--clock`: the bag already contains the simulation's `/clock`.
