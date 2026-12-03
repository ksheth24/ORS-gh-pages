# simple_mission: one boat, a few points relative to its start

Tell the boat "go 5 m ahead, then 3 m to the left". Points are `(forward, left)` pairs in meters, measured from where the boat is and where it points when you call `start`. No map coordinates needed.

```
legs: [5.0, 0.0,  5.0, 3.0]      # point 1: 5 m ahead | point 2: 5 m ahead + 3 m left
                                 # negative "left" = right
```

It sends `/cmd_vel` through the lab controllers (unchanged):
`simple_mission → /cmd_vel → direct_thrust_controller → throttle_controller → thrusters`

## 1. Simulation

Inside the stinger-software container, every terminal sourced (`source /opt/ros/jazzy/setup.bash && source ~/colcon_ws/install/setup.bash`).

```sh
# T1
ros2 launch stinger_bringup vehicle_sim.launch.py
# T2
ros2 launch stinger_controller direct_controller.launch.py
# T3: wait until it prints READY (~10 s)
ros2 run coop_slam_missionplan simple_mission --ros-args \
  -p use_sim_time:=true \
  -p odom_topic:=/ground_truth/stinger/odometry \
  -p gps_topic:=/stinger/gps/fix \
  -p arrive_radius:=0.5 \
  -p legs:="[5.0, 0.0, 5.0, 3.0]"
# T4: go
ros2 service call /simple_mission/start std_srvs/srv/Trigger
```

T3 should print `START`, `reached waypoint 1/2`, `reached waypoint 2/2`.

## 2. Real boat

1. Outside, on the water: `ros2 launch stinger_bringup hardware.launch.py`. Wait for GPS fix (`ros2 topic echo /stinger/gps/fix` only prints with a fix).
2. Heading check: turn the boat ~90° left by hand; yaw in `/stinger/odometry/filtered` must go **up** ~90°. If not, stop here.
3. Point the boat at open water. Have `teleop_keyboard` ready in another terminal.
4. `ros2 launch coop_slam_missionplan simple_mission_hw.launch.py` (add `params:=<path>/simple_mission_pool.yaml` for the small pool). Wait for `READY`.
5. `ros2 service call /simple_mission/start std_srvs/srv/Trigger`
6. Record a bag of the run.

## Stop

```sh
ros2 service call /simple_mission/stop std_srvs/srv/Trigger
```

Always call `stop` before Ctrl+C: Ctrl+C on the launch also stops the lab controllers, and the motor node keeps its last command. If the node doesn't exit with Ctrl+C, run `pkill -f simple_mission`.

The node stops on its own when it finishes, loses odometry or GPS, leaves the geofence (30 m hardware, 5 m pool) or times out. Each motor is capped at 30 % by `throttle_controller`.

Don't run `go_to_point`/`follow_path` with `config/hardware.yaml` at the same time: they would fight over the motors.

## Parameters you will change

| Parameter | Hardware default | Meaning |
|---|---|---|
| `legs` | `[10, 0, 10, 10]` | (forward, left) points in meters |
| `arrive_radius` | 2.5 m | counts as reached within this distance (GPS error is 1–3 m) |
| `max_surge_cmd` / `max_yaw_cmd` | 100 / 30 | speed / turning (~15 % / ~10 % per motor on hardware) |

Configs: `config/simple_mission_hw.yaml` (open water), `config/simple_mission_pool.yaml` (6 × 3 m pool).
