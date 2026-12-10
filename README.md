# Cooperative mapping with two Stingers

Follow the [Stinger `multi-vehicle` README](https://github.com/gt-marine-robotics-group/stinger-software/blob/multi-vehicle/README.md) for container setup and simulation commands.

| Repository | Purpose |
| --- | --- |
| [Stinger](https://github.com/gt-marine-robotics-group/stinger-software/tree/multi-vehicle) | Vehicle description, sensors, control, and localization. Use `multi-vehicle` (`a949dfd` inspected). |
| [Lyoko](https://github.gatech.edu/ASDL-Robotics/lyoko/tree/stinger-support) | Fleet simulation. Use `stinger-support` (`6057287` inspected); integration is pending #7. |
| [coop-slam](https://github.gatech.edu/ASDL-Robotics/coop-slam) | Mapping, recording, and evaluation. |
| [Qix](https://github.gatech.edu/ASDL-Robotics/qix) | ROS 2 Jazzy container environment. |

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
Publish each boat's URDF transforms so the mapper can locate its lidar.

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

Ground truth is the default when `pose_source` is omitted. Both modes preserve
the scan header's frame and use the boat's published URDF transforms. On a
shared TF graph, each boat's scan frame must be globally unique and match its
URDF frame. In EKF mode, set each `*_ekf_frame_prefix` to the corresponding
boat's base and odometry frame prefix. In ground-truth mode, each odometry
message's `child_frame_id` must match its boat's URDF base frame. Disable any
EKF TF broadcaster for that base frame to avoid competing TF parents.

Bag replay requires the matching URDF transforms. EKF replay also requires the
estimated TF chain or the inputs and nodes to regenerate it.

### Ground-truth launch inputs and replay

The defaults are `/{boat}/laser/scan` and `/ground_truth/{boat}/odometry`
for `stinger` and `stinger2`. If your simulation publishes other names, use
`stinger_scan_topic`, `stinger_odometry_topic`, `stinger2_scan_topic`, and
`stinger2_odometry_topic` launch arguments.

To test the same launch from the two-boat recording with Gazebo closed, start
the mapper, then run this from the directory containing the MCAP:

```bash
ros2 bag play -s mcap two_boat_circles_20261113_0300_0.mcap --start-paused \
  --topics /clock /tf_static /stinger/laser/scan /stinger2/laser/scan \
  /ground_truth/stinger/odometry /ground_truth/stinger2/odometry
```

Press Space when RViz is ready. If the recording lacks matching scan frame IDs
or URDF mount transforms, use a recording with those inputs.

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

Then build and follow Stinger's [multi-boat launch instructions](https://github.com/gt-marine-robotics-group/stinger-software/blob/multi-vehicle/README.md#multi-boat-simulation).
