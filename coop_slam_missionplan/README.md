# coop_slam_missionplan

Autonomous waypoint and zigzag (coverage) navigation for the Stinger. This is
the first layer that lets a boat drive itself: it turns a list of waypoints into
port/starboard thrust commands, so a mapping run no longer needs a person on
`teleop-keyboard`.

Status: tested in Gazebo with one boat (`stinger`) using ground-truth odometry.
Not yet run with EKF odometry, with two boats, or on hardware.

## Layers

```
coverage.py       where to go     rectangle -> zigzag waypoints (lawnmower)
path_guidance.py  where to point  line-of-sight (LOS) guidance along the current lane
control.py        how hard        heading PD + distance-scaled surge -> port/stbd thrust
```

- **Zigzag**: lanes of constant y (or x) spaced `lane_spacing` apart, alternating
  direction, starting at `start_corner`. `split_area()` divides a rectangle into
  two halves (one per boat) for the two-boat run.
- **LOS guidance**: the bow points at a spot `lookahead` metres ahead of the
  boat's projection onto the current lane, which pulls it back onto the line.
  Aiming straight at the waypoint instead made lanes bow up to ~1.3 m off line.
- **Controller**: `turn = k_yaw * heading_error - k_yaw_rate * yaw_rate`;
  `surge = k_surge * distance * max(0, 1 - |heading_error| / turn_in_place_deg)`;
  `port = surge - turn`, `stbd = surge + turn`, scaled by `max_thrust`.
  Surge fades to zero when the boat is badly mis-pointed, so it turns before
  driving. Without this, the slow-turning sim boat orbited the goal for ~3 min.
- **Safety**: thrust is zero until odometry arrives, when odometry is older
  than `odom_timeout`, after the final waypoint, and on Ctrl+C.

`coverage.py`, `path_guidance.py` and `control.py` have no ROS dependency and are unit-tested.

## Nodes

| Executable | Purpose |
|---|---|
| `follow_path` | Drives the zigzag. Publishes the planned path on `/follow_path/path` (`nav_msgs/Path`). |
| `go_to_point` | Drives to one `(goal_x, goal_y)`; the goal can be changed live with `ros2 param set`. Useful for tuning. |
| `simple_mission` | First real-water test: a few points relative to the start pose, sent as `/cmd_vel` through the lab controllers. See [README_simple_mission.md](README_simple_mission.md). |

Inputs and outputs (defaults in `config/`):

| | Simulation | Hardware (untested) |
|---|---|---|
| Odometry | `/ground_truth/stinger/odometry` | `/stinger/odometry/filtered` |
| Port thrust | `/stinger/thruster_port/cmd_thrust` (`std_msgs/Float64`) | `/thrusters/left/thrust` ([-100, 100]) |
| Starboard thrust | `/stinger/thruster_stbd/cmd_thrust` | `/thrusters/right/thrust` |

## Run (simulation)

Inside the stinger-software container, with `vehicle_sim.launch.py` running:

```sh
cd ~/colcon_ws
colcon build --packages-select coop_slam_missionplan --symlink-install
source install/setup.bash
python3 -m pytest -q src/coop-slam/coop_slam_missionplan/test   # adjust to your checkout path

ros2 launch coop_slam_missionplan zigzag_sim.launch.py
# override the area or spacing:
ros2 launch coop_slam_missionplan zigzag_sim.launch.py x_min:=-6.0 lane_spacing:=3.0
```

The area is in the odometry frame: the boat spawns at (0, 0) facing +x. Check
in Gazebo that the rectangle is open water (there is an obstacle about 6 m
ahead of the spawn point in the default world).

Emergency stop from any terminal:

```sh
ros2 topic pub --once /stinger/thruster_port/cmd_thrust std_msgs/msg/Float64 "{data: 0.0}"
ros2 topic pub --once /stinger/thruster_stbd/cmd_thrust std_msgs/msg/Float64 "{data: 0.0}"
```

Record a run for the mapper (start the recording before the zigzag):

```sh
ros2 bag record -s mcap -o ~/bags/zigzag_v1 \
  -e "/clock|/tf|/tf_static|/stinger/.*|/ground_truth/stinger/.*|/follow_path/.*" \
  -x ".*image.*"
```

## Results (Gazebo, one boat, ground-truth odometry)

Area x in [-4, 3], y in [-2, 5], `lane_spacing` 2.5 m, `lookahead` 1.0 m,
`max_thrust` 10:

| Metric | Value |
|---|---|
| Waypoints reached | 8 / 8, each within 0.50 m |
| Mission time | 178 s sim time (467 s wall; Gazebo ran at ~0.38x real time) |
| Off-line error on lanes | mean 0.25 m, max 0.58 m |
| Straight-line speed at thrust 10 | ~1.16 m/s |
| Turn rate in place, full differential thrust | ~2.7 deg/s |

Most of the mission time is spent turning: the sim boat turns slowly, so each
lane change takes 20-40 s. Longer lanes reduce that overhead.

## Tuning

| Symptom | Change |
|---|---|
| Wobbles around the heading | lower `k_yaw` or raise `k_yaw_rate` |
| Turns too slowly | raise `max_thrust` and lower `max_surge` by the same factor |
| Lanes bow off the line | lower `lookahead` (too low makes it twitchy with GPS noise) |
| Overshoots waypoints | lower `k_surge` or raise `arrival_radius` |

## Known limitations / next steps

- Ground-truth odometry only so far; next run uses `/stinger/odometry/filtered`.
- One boat; two boats on split halves from opposite corners is next
  (`split_area()` is already in place; topics and frames per boat follow #2).
- No obstacle avoidance: the area must be open water.
- `config/hardware.yaml` follows the stinger-software README topic names and
  is untested. Use a low `max_thrust`, keep teleop ready, and review with a
  mentor before running on a tug.
