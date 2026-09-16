# Two Stingers in Gazebo

Status: planned; there is no executable fleet launch yet.

## M1: two independently operated simulated tugs

Use one existing stinger_sim world, two copies of the existing description,
one workstation and the existing ROS 2/qix setup. Start with direct per-tug
thruster commands so PID tuning does not block the demonstration.

Acceptance:

- One Gazebo server/world; two models at distinct, fixed initial poses.
- Command each tug separately; only the intended tug receives each command.
  Allow passive motion from simulation physics.
- Separate laser, IMU, GPS and camera streams for the simulated sensors.
- Unique body/sensor frame IDs, one robot-state publisher per tug, one publisher
  per TF edge, and simulation time on every consuming node.
- One /clock bridge; truth streams separate from estimated TF.
- A documented launch command and bounded smoke check work after restart.
- The existing `ros2 launch stinger_bringup vehicle_sim.launch.py` retains its
  original single-tug names and topics.

These are proposed fleet interfaces, not currently implemented stock interfaces:

| Item | Contract |
| --- | --- |
| Model names / ROS namespaces | stinger_1, stinger_2 |
| Sensors | `/{robot}/laser/scan`, `/{robot}/imu/data`, `/{robot}/gps/fix`, `/{robot}/camera_0/image_raw` |
| Commands | `/{robot}/thruster_port/cmd_thrust`, `/{robot}/thruster_stbd/cmd_thrust` |
| Frames | `{robot}/base_link`, `{robot}/lidar`, consistently prefixed description frames |
| Estimated odometry, when enabled | `/{robot}/odometry/filtered`; `{robot}/odom` |
| Evaluation truth | `/ground_truth/{robot}/odometry`; never a competing estimated TF publisher |

Parameterize model name, ROS namespace and frame prefix upstream, retaining
legacy defaults. Update xacro links/joints, plugin topics, message frame IDs and
bridges together. ROS namespaces alone cannot isolate them.

## M2: recording and replay

Record a short fixed command sequence, observations, calibration, clock and
required TF. Store truth separately. Replay allowed observations without Gazebo
or hardware, preserving acquisition timestamps and using one clock authority.
Keep source revisions, image identity, initial poses and effective settings.

## M3: baseline mapping and evaluation

Start with one pose-fed 2D laser map per tug on the workstation. Explicit oracle
poses first isolate mapping errors; label these runs known-pose mapping.
Then compare with Stinger's IMU/GPS localization estimates. Only joint pose/map
estimation should be called SLAM.

Use static obstacles and score observed geometry. World assets are simulation
and evaluation inputs, not mapper inputs. Establish the truth frame and initial
pose convention rather than assume local odometry origins coincide. Shared-map
fusion comes later.

Learned-map adapters should reuse these input/evaluation contracts. Hardware
repairs, onboard neural mapping and distributed optimization do not block these
simulation milestones. See [draft issues](../../docs/issues.md).
