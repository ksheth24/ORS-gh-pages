# Two-Stinger implementation sequence

Implementation instructions based on the source review of 2026-09-29. New
filenames and commands below are proposed deliverables, not existing features.
Run ROS/Gazebo commands inside the existing Linux/qix development environment.
This guide does not install or launch anything by itself.

## 0. Pin the starting point

Use `stinger-software` for vehicle changes and `coop-slam` for the experiment.
Use `gt-bbx` as a reference; changing it is unnecessary for this milestone.

In Stinger, create `feat/multi-instance` from the agreed integration revision
(the reviewed local branch is `feat/qixstack`, `c9d4516`). Preserve the local
uncommitted qix configuration. Port the spawn-argument portion of Keshav's
`d552441` with attribution; do not adopt its replacement of the single-boat
launch or generated Python bytecode. In coop-slam, use
`feat/two-stinger-baseline`. Do not reset existing uncommitted work.

Record source SHAs/dirty state, mounted source paths, image identity, ROS and
Gazebo versions in `experiments/two_stingers/environment.md`. Record
`ros2 pkg prefix stinger_bringup` so students can tell which installed source
they are running. First run the existing single-boat launch and capture its
topics/frames as the compatibility reference.

## 1. PR A: one reusable vehicle instance in stinger-software

Add `stinger_bringup/launch/vehicle_instance.launch.py`. It starts one boat's
spawn, description publisher, bridge, and optional localization; never a world
or clock bridge. Expose these arguments:

| Argument | Example | Meaning |
| --- | --- | --- |
| `model_name` | `tug_a` | Gazebo entity identity |
| `vehicle_namespace` | `alpha` | ROS node/topic namespace |
| `frame_prefix` | `alpha/` | Prefix baked into description frame names |
| `world_name` | `default_world` | SDF world entity name |
| `x,y,z,roll,pitch,yaw` | `0,0,0,0,0,0` | Spawn pose |
| `use_sim_time` | `true` | Clock selection |
| `enable_localization` | `false` | Enable the estimator graph |

Do not derive Gazebo identity from the ROS namespace. Normalize leading and
trailing slashes once; reject duplicate model names, namespaces, or frame
prefixes in a fleet configuration. Generate the effective topic/frame/bridge
configuration once and pass it to downstream launches.

Add a small helper in `stinger_bringup/stinger_bringup/instance_config.py` for
name normalization, topic/frame construction, and bridge/config generation.
Resolve LaunchConfigurations inside an OpaqueFunction before producing Python
dictionaries or calling xacro. Use typed booleans for ROS parameters.

### Description changes

Edit all of these together:

- `stinger_description/urdf/stinger_tug.urdf.xacro`
- `stinger_description/models/stinger_base/stinger_base.xacro`
- `stinger_description/models/stinger_base/components/sensors.xacro`
- `stinger_description/models/stinger_base/components/thrusters.xacro`

Add top-level xacro arguments for namespace, model identity as needed by
plugins, and frame prefix. Pass values explicitly through macros. For example,
inside a macro whose parameters include `frame_prefix` and `topic_root`:

```xml
<link name="${frame_prefix}lidar"/>
<!-- Apply the same prefix to the joint, parent/child references,
     and gazebo reference surrounding this sensor. -->
<topic>${topic_root}/laser/scan</topic>
<gz_frame_id>${frame_prefix}lidar</gz_frame_id>
```

Update every link/joint reference, including hydrodynamics `link_name`, thruster
`joint_name`, and `<gazebo reference=...>`. Prefix the camera header frame too;
its current macro has no explicit `gz_frame_id`. Keep sensor-local names
consistent, and validate the resulting headers. Do not also enable
robot_state_publisher's frame prefix: these link names are already prefixed.

For the existing default-thruster-topic scheme, the generated bridge target is:

```text
/model/{model_name}/joint/{actual_prefixed_prop_joint_name}/cmd_thrust
```

For `model_name=tug_a`, `frame_prefix=alpha/`, and prefixed joint
`alpha/prop_joint_port`, that becomes:

```text
/model/tug_a/joint/alpha/prop_joint_port/cmd_thrust
```

Check the actual endpoint with `gz topic -l`; do not assume the old unprefixed
joint path survives. An explicit plugin topic is also possible, but whichever
scheme is selected must be generated identically in plugin and bridge.
[Gazebo Thruster parameters](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1Thruster.html).

### Spawn and bridge changes

Update `stinger_description/launch/spawn.launch.py` to accept the arguments,
process xacro with mappings, and pass model, world, and pose to `ros_gz_sim create`.
Have this launch own the single robot-state publisher for its instance. Use the
same processed description for spawn and TF. Set simulation time at creation.

Split `stinger_sim/config/bridge.yml` logically into one clock configuration
and generated per-vehicle configurations. A bridge entry for alpha's laser is:

```yaml
- ros_topic_name: /alpha/laser/scan
  gz_topic_name: /alpha/laser/scan
  ros_type_name: sensor_msgs/msg/LaserScan
  gz_type_name: gz.msgs.LaserScan
  direction: GZ_TO_ROS
```

Use GZ_TO_ROS for sensors/truth and ROS_TO_GZ for thrust. Truth output goes to
`/ground_truth/alpha/odometry`; its Gazebo input follows `model_name`. Do not
bridge Gazebo truth transforms onto estimated `/tf`. Generate unique temporary
config paths per launch instance if passing YAML files to parameter_bridge.

### Localization and controller changes

Edit `stinger_bringup/launch/localization.launch.py`:

- Accept namespace, frame prefix, and clock arguments.
- Remove its duplicate robot-state publisher for composed startup. Preserve
  standalone use through an explicit `publish_description` option if needed.
- Load `ekf.yaml`/`navsat_transform.yaml` as tuning dictionaries, then override
  instance-specific values before passing them to namespaced nodes. Avoid
  relying on a YAML node selector that stops matching after namespacing.
- Use local topics `imu/data`, `imu/relative`, `gps/fix`, `odometry/gps`,
  `odometry/filtered`; explicitly remap NavSat's `imu/data` input to
  `imu/relative`. Verify actual subscriptions in the installed version.
- Set `base_link_frame=alpha/base_link`, `odom_frame=alpha/odom`,
  `map_frame=alpha/map`, and `world_frame=alpha/odom` for the initial existing
  single-filter configuration. This preserves the current estimator design;
  globally corrected versus continuous local odometry is a later improvement.

In `imu_republisher.py`, parameterize its input/output topics and target body
frame, including the output `header.frame_id`. Use the acquisition timestamp
for transforms where time-dependent transforms are involved.

In velocity, direct-thrust, and throttle controllers, replace fixed vehicle
endpoints with configurable topics. The fleet path uses `cmd_vel`, `cmd_wrench`,
`odometry/filtered`, `thruster_port/cmd_thrust`, and `thruster_stbd/cmd_thrust`
relative to each node's namespace. Apply the namespace once, following gt-bbx's
launch patterns. Retain legacy defaults/remappings for existing standalone use.

Hardware driver parity is a follow-on: `sensors.launch.py`, `imu.py`, `gps.py`,
`camera.py`, the lidar driver's launch parameters, and the chosen motor driver
must use the same interface. Do not interpret simulation validation as proof
that field motor command units, heading calibration, or sensor frames work.

### Preserve the single-boat entry point

Add `stinger_sim/launch/world.launch.py` for only world startup plus one clock
bridge. Keep `stinger_sim/launch/sim.launch.py` as a compatibility wrapper if
existing callers rely on its current bridges. Have
`stinger_bringup/launch/vehicle_sim.launch.py` compose the world launch and one
vehicle instance with explicit legacy settings/remappings.

Legacy is not a uniform namespace: sensors/thrust use `/stinger/...`, while
odometry is `/odometry/filtered` and body/odom frames are unprefixed. Preserve
this deliberately with a legacy topic override dictionary rather than globally
moving everything under `/stinger`. Fleet configuration uses the uniform
per-robot contract. Preserve `/ground_truth/odometry` for the legacy wrapper.

Install new launch/config files and declare actual package dependencies.
Current setup.py/CMakeLists glob/directory rules install many of these already;
verify the installed package share, not only the source checkout.

PR A checkpoint: generated alpha/bravo descriptions and bridges are disjoint;
single-boat behavior still works; one renamed instance works with
`model_name=tug_a`, `vehicle_namespace=alpha`, `frame_prefix=alpha/`.

## 2. PR B: fleet launch and checks in coop-slam

Add one ROS package under `ros/coop_slam_ros/` for launch installation and ROS
adapters. Keep existing root `launch/`, `mapping/`, `evaluation/`, and
`experiments/` as the source locations; explicitly install their required
resources/modules through the package. Do not depend on the caller's working
directory or incidental PYTHONPATH. Build using explicit package base paths
if the repository's exploratory Python project affects colcon discovery.

Add `launch/two_stingers.launch.py` and
`experiments/two_stingers/fleet.yaml`:

```yaml
world:
  file: default.world
  name: default_world
use_sim_time: true
enable_localization: false
robots:
  - model_name: stinger_1
    vehicle_namespace: stinger_1
    frame_prefix: stinger_1/
    pose: [0, 0, 0, 0, 0, 0]
  - model_name: stinger_2
    vehicle_namespace: stinger_2
    frame_prefix: stinger_2/
    pose: [0, 5, 0, 0, 0, 0]
```

The launcher includes world.launch once and vehicle_instance.launch twice.
Wait for world readiness with a bounded deadline before spawning; do not rely
solely on a fixed sleep. Scope included launch configurations per instance.

Add `scripts/check_two_stingers.py`, installed as `check_two_stingers` in the
ROS package. Use sensor-data-compatible subscription QoS and transient-local
QoS for static TF. Start command monitors before publishing; wait for endpoint
discovery and use a quiet baseline. Test each boat with distinguishable bounded
command sequences; return both thrusters to zero in cleanup. Observe both ROS
and Gazebo endpoints and confirm intended model response. Disable other command
publishers during the check. Count unexpected matching commands on the other
boat as failure, not its passive drift.

Also check model existence, graph ownership, nonempty sensor streams, header
frames, acquisition-time TF availability, simulation clock parameters, and
single-authority TF edges. Dynamic TF from the estimator is required only when
localization is enabled; base-to-sensor transforms are always required.

The script exits nonzero on failure, times out, and writes JSON. Run the fleet
twice from clean shutdown, and repeat with alpha/bravo names, then with
localization enabled. Include a deliberate misrouting configuration to show
that the checker detects a real fault.

Proposed commands after implementation:

```bash
ros2 launch coop_slam_ros two_stingers.launch.py fleet_config:=/absolute/path/fleet.yaml
ros2 run coop_slam_ros check_two_stingers --fleet-config /absolute/path/fleet.yaml
```

Existing commands useful while debugging:

```bash
ros2 node list
ros2 topic info /stinger_1/laser/scan --verbose
ros2 topic echo /stinger_1/laser/scan --once --field header
ros2 param get /stinger_1/robot_state_publisher use_sim_time
ros2 run tf2_ros tf2_echo stinger_1/base_link stinger_1/lidar
gz topic -l
```

These manual checks supplement the bounded checker; they do not prove
acquisition-time TF correctness or command isolation by themselves.

## 3. PR C: record and replay in coop-slam

Add `datasets/two_stingers/topics.yaml` with explicit observation, pose, truth,
TF, and command groups; `scripts/record_two_stingers.py`; and
`scripts/replay_two_stingers.py`. Install executable adapters in the ROS package.

Record raw scans/IMU/GPS, extrinsics, required TF, timestamps, and estimated
odometry. Save truth as a separate evaluation stream/artifact; record control
history separately for provenance. Store large bags outside Git. Write a
manifest using the fields in datasets/README.md, including effective fleet
config, revisions, calibration, checksums, and pose convention.

For replay, start no Gazebo/hardware and exclude commands. Use the bag player's
clock and do not also replay a recorded /clock topic. Choose either recorded
estimated poses/TF or rerun localization from raw observations; never replay
an estimator's TF while another estimator publishes that same edge. Keep the
source bag finalized and verify a fresh process can reopen it.

Acceptance: sensor counts/timestamp ranges match the recording; no unresolved
required transforms; missing transforms and invalid timestamps are reported;
the same replay produces the same mapping inputs without a live simulator.

## 4. PR D: known-pose laser mapping in coop-slam

Add `mapping/occupancy_grid.py` (ROS-independent ray tracing and log-odds),
`mapping/pose_sources.py` (timestamped pose selection/interpolation), and a thin
ROS adapter in `ros/coop_slam_ros/`. Install the core modules explicitly; keep
Torch/GTSAM exploratory dependencies out of this baseline's runtime path.

Input contract: LaserScan, sensor extrinsic transform, timestamped base pose,
grid resolution/bounds, and explicit pose-source mode. Interpolate pose at
scan time, compose world-to-base with base-to-laser, transform rays, mark free
cells along valid rays and occupied hit cells. Keep unseen cells unknown.
Define no-return/max-range handling and drop/count malformed scans. State the
initial planar, no-deskew assumption and use slow, calm-water/simulation runs.

Start with a tiny deterministic fixture under tests/fixtures. Test a known
wall, nonzero sensor offset, translated/rotated boat poses, unknown space, and
missing timestamps/transforms. Publish separate per-boat OccupancyGrid maps
and save grid data, metadata, processed/dropped counts, and runtime.

Oracle mode consumes only the explicitly selected truth poses. Confirm what
the Gazebo odometry numbers mean at the nonzero spawn pose; changing frame_id
does not transform coordinates. If needed apply a measured/documented
world-to-truth-frame transform before mapping. Keep oracle poses in the mapper
instead of publishing competing odom-to-base transforms.

Add `evaluation/evaluate_mapping.py`: observed-wall geometry error and coverage
against separately held-out truth. A perfect-pose run measures mapping error,
not localization performance. Do not hand the world model to the mapper.

## 5. PR E: estimated poses and shared mapping

Run the same mapper with each boat's filtered odometry, holding scan data and
mapping settings fixed. Add an explicit alignment from each local pose frame
to a shared ENU/map frame, based on a declared common datum and validated
earth-referenced heading (or a clearly labeled oracle alignment experiment).
Do not assign both local frames the name `map` and assume they coincide.

Evaluate estimated trajectories and map error separately. Test that removing
or perturbing evaluation truth does not alter estimated-mode map output.
Retain localization covariance and record assumptions about heading, initial
pose, and GNSS quality. The current single EKF can jump with GNSS updates;
introduce local continuous odometry and global corrections before relying on
it for a SLAM/control interface that requires continuity.

Once common-frame transforms are established, integrate both boats' original
observations into a single grid, processing each scan once. Keep per-boat maps
as controls and report one-boat versus two-boat geometry error and coverage.
Do not add already fused posterior grids repeatedly. This is centralized
cooperative mapping with supplied poses.

## 6. Separate follow-on: Lyoko adapter

In `lyoko_gz_bringup/launch/spawn_experiment.launch.py`, respect each vehicle's
`sitl` and `initial_pose` instead of overwriting them; retain previous defaults
for existing BlueBoat scenarios where needed. Correct `world_pkg` to the
`world_package` argument consumed by spawn_robot. Normalize/serialize structured
vehicle arguments once instead of stripping JSON quotes.

Register Stinger in `config/default_vehicles.yaml` using
`description_package: stinger_description`, `bringup_package: stinger_bringup`,
and `urdf_name: stinger_tug`. Add a dedicated `bringup_lyoko.launch.py`, and
select it through the scenario's launch_file field. It starts description/TF
and optional localization only: Lyoko already creates the model and bridge.

Adapt spawn_robot's xacro mappings to pass Stinger's model_name/frame_prefix
and namespace explicitly. Its current entity name is namespace + '_' +
urdf_name, so bridge/plugin targets must match that generated identity.
Add bridge metadata in the syntax supported by the installed
urdf_bridge_builder and verify its generated entries against the already
working Stinger bridge configuration; its dependency source is not present in
the reviewed local repositories, so do not guess the metadata schema.

Add a Stinger scenario in coop-slam with `sitl: none` and explicit poses, and
rerun the exact same isolation checker. Include no second world/clock/bridge
or robot-state publisher. Test a legacy BlueBoat scenario for regressions.

## 7. Separate research milestone: cooperative SLAM

Keep timestamped keyframes/submaps and their contributing scans. Add per-boat
odometry factors, optional GNSS priors, and proposed cross-boat scan/submap
matches. Validate overlap and reject inconsistent matches before adding
inter-robot constraints to a joint pose graph. Anchor its coordinate gauge.
After optimization, rebuild or reposition affected submaps so pose corrections
also correct the map. Compare independent SLAM and joint SLAM on the same
recordings, including false matches and weak overlap. Distributed execution is
a later architectural choice, not required for this centralized baseline.

Relevant source documentation:

- [Gazebo odometry publisher](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1OdometryPublisher.html)
- [ROS/Gazebo bridge](https://github.com/gazebosim/ros_gz/blob/ros2/ros_gz_bridge/README.md)
- [GPS integration and local/global estimation](https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ros2/doc/integrating_gps.rst)
