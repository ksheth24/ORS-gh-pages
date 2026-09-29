# Draft issues: two-Stinger mapping baseline

Copy each issue into its listed repository and add it to the project board.
IDs below are planning references, not existing GitHub issue numbers. Proposed
files are deliverables to create during implementation.

## Suggested timeline

Estimates are hands-on working days, not calendar commitments. Assign people and
account for student availability, hardware access, and integration time before
setting dates. Hardware inventory can proceed alongside simulation work.

| ID | Draft title | Repository | Depends on | Estimate | Milestone |
| --- | --- | --- | --- | --- | --- |
| 1 | Reproduce and characterize the current two-Stinger sim | stinger-software (branch) | — | 0.5–1 day | Independent boats |
| 2 | Isolate Stinger topics, frames, and control | stinger-software + linked coop-slam PR | 1 | 2–4 days | Independent boats |
| 3 | Record and replay mapping inputs | coop-slam | 1; 2 for fleet bag | 1–2 days | Simulation map |
| 4 | Implement a pose-fed laser occupancy-grid mapper | coop-slam | Analytic fixture (start in parallel); 2 for input contract; 3 for integration | 2–4 days | Simulation map |
| 5 | Evaluate and combine two boats' maps | coop-slam | 2, 3, 4 | 2–3 days | Simulation map |
| 6 | Validate physical Stinger sensors and control interface | stinger-software | Lab access; 2 for interface parity | 1–2 days plus repairs | Field readiness |
| 7 | Integrate namespaced MAVROS with Stinger SITL | stinger-software | 2; autopilot architecture decision | 3–6 days | Autopilot path |
| 8 | Reproduce a map from one physical Stinger | coop-slam + vehicle fixes | 3, 4, 6; 7 if MAVROS selected | 2–3 days plus field access | Physical-boat baseline |
| 9 | Combine recordings from two physical Stingers | coop-slam | 5, 8 on both boats | 2–4 days plus field access | Physical-boat baseline |

Suggested order: **1 → 2 → 3 → 4 → 5** for the simulation demonstration.
Start 4 with a small synthetic fixture while 2/3 are underway. Run 6 in parallel.
If adopting an autopilot, complete 7 and its hardware integration before using
that backend in 8. Then complete 9. Lyoko migration and cooperative SLAM follow
these milestones rather than blocking them.

## Issue 1 — Reproduce and characterize the current two-Stinger sim

**Repository:** stinger-software (`multi-vehicle` branch) + notes in coop-slam.
**Milestone:** Independent boats. **Estimate:** 0.5–1 day. **Depends on:** none.
**Suggested owner:** student who implemented spawning.

The [`d552441` spawn change](https://github.com/ksheth24/stinger-software/commit/d552441f22b96636bbaed22d520b4107d5793cad)
(+43/-3, from the ksheth24 fork) parameterizes `stinger_description/launch/spawn.launch.py`
with `robot_name`/`x`/`y`/`z`, namespaces the `robot_state_publisher`, and calls the
spawn twice from `stinger_bringup/launch/vehicle_sim.launch.py` as `stinger_1` at
(0,0) and `stinger_2` at (0,5). This places two hulls in one world but does **not**
isolate them. This issue reproduces that state and produces an evidence-backed gap
list that becomes the scope of Issue 2. No new isolation work here.

**Setup:**

- [ ] Create branch `multi-vehicle` off `main` on the org repo. Cherry-pick
      `d552441` from the fork so Keshav stays as commit author:
      `git remote add ksheth https://github.com/ksheth24/stinger-software.git`
      `git fetch ksheth`; `git checkout -b multi-vehicle origin/main`;
      `git cherry-pick d552441f22b96636bbaed22d520b4107d5793cad`.
      Drop the stray `__pycache__/*.pyc` files from the cherry-pick.
- [ ] Record the environment: qixstack revision, image identity, ROS 2 Jazzy /
      Gazebo versions, mounted source paths, and exact build + launch commands.

**Reproduce:**

- [ ] Build and `ros2 launch stinger_bringup vehicle_sim.launch.py`. Confirm two
      hulls at (0,0) and (0,5) and that a clean restart reproduces it.

**Characterize the gaps (the real deliverable — attach command output):**

- [ ] Already distinct: two models (`stinger_1`,`stinger_2`) and two
      `robot_state_publisher` nodes under `/stinger_1`,`/stinger_2` (`ros2 node list`).
- [ ] Shared sensor topics: both boats publish the single `stinger/...` topics baked
      into `components/sensors.xacro` — `stinger/laser/scan`, `stinger/imu/data`,
      `stinger/gps/fix`, `stinger/camera_0/image_raw` (`ros2 topic list`; note no
      `/stinger_1/...`).
- [ ] Shared TF frames: both publishers emit identical unprefixed frames
      (`base_link`, `hull_link`, `lidar`, `imu_link`, `gps_link`,
      `thruster_port/stbd`). Show the collision with `ros2 run tf2_tools view_frames`.
- [ ] Shared command/plugin endpoints: thruster joints `prop_joint_port/stbd`, bridge
      `/model/stinger/joint/prop_joint_*/cmd_thrust`, single `/ground_truth/odometry`
      from `/model/stinger/odometry_with_covariance`. Confirm `stinger_sim/config/bridge.yml`
      still references model `stinger`.
- [ ] Localization off: the include in `vehicle_sim.launch.py` is commented
      (`# TODO: Uncomment after completing section 4`).

**Acceptance:** two hulls spawn in one world and restart cleanly; a written gap
table (with attached command output) lists distinct vs. still-shared streams
(sensor topics, TF frames, thruster endpoints, ground-truth odometry,
localization). That table is referenced by Issue 2. Attach run instructions and
source revisions.

## Issue 2 — Isolate Stinger topics, frames, and control

**Repository:** stinger-software (`multi-vehicle` branch); fleet launch + checker
in a linked coop-slam PR. **Milestone:** Independent boats. **Estimate:** 2–4 days.
**Depends on:** #1. **Suggested owner:** student who implemented spawning.

`d552441` renames models and namespaces the description publishers, but a ROS
namespace does **not** rewrite: SDF `gz_frame_id` strings, the `<topic>` values in
`components/sensors.xacro`, URDF link/joint names, or Gazebo plugin
`joint_name`/`link_name` references. Those are hardcoded to a single `stinger` /
unprefixed identity. This issue threads a `frame_prefix` (and matching model name)
through the description, bridge, and drivers so both boats produce genuinely
separate frames, topics, and command endpoints.

**Read first (reference implementations):**

- `asdl-blueboat/asdl_blueboat_description/urdf/asdl_blueboat.urdf.xacro`:
  how a namespace/prefix flows into links, joints, and macro args.
- `asdl-blueboat/asdl_blueboat_bringup/launch/bringup.launch.py`:
  resolving config and applying `GroupAction` + `PushRosNamespace` once per vehicle.
- `asdl-blueboat-ext/asdl_blueboat_ext_bringup/asdl_blueboat_ext_bringup/load_lidar_config.py`
  (`patch_runtime_params`): explicitly setting a sensor `frame_id` at runtime.

**Current hardcoded identities to parameterize:**

| File | Hardcoded now | Needs to become |
| --- | --- | --- |
| `components/sensors.xacro` | `<topic>stinger/laser/scan</topic>`, `stinger/imu/data`, `stinger/gps/fix`, `stinger/camera_0/image_raw`; `gz_frame_id` = `lidar`/`imu_link`/`gps_link` | `${prefix}/...` topics and prefixed `gz_frame_id` |
| `stinger_base.xacro` | links `base_link`,`hull_link`,`hull_port/stbd_link`; hydro/odometry plugins `<link_name>base_link</link_name>` | prefixed link names + prefixed plugin `link_name` |
| `components/thrusters.xacro` | links `thruster_${id}`,`propeller_${id}`; plugin `<joint_name>prop_joint_${id}</joint_name>` | prefixed link/joint names; plugin joint matches |
| `stinger_tug.urdf.xacro` | `base_link`, `hull_joint` | accept `prefix` arg, pass into `stinger_base` macro |
| `stinger_sim/config/bridge.yml` | model `stinger`, `/model/stinger/joint/prop_joint_*/cmd_thrust`, `/ground_truth/odometry` | per-model generated entries; separate clock bridge |
| `stinger_bringup/launch/localization.launch.py` | `robot_state_publisher` (no ns), navsat remaps `/stinger/imu/relative`,`/stinger/gps/fix` | namespaced, per-boat topics/frames |
| `stinger_bringup/stinger_bringup/imu_republisher.py` | subs `/stinger/imu/data`, pubs `/stinger/imu/relative`, hardcoded `target_frame='base_link'` | parameterized in/out topics + target frame |

**Implementation:**

- [ ] Extend `spawn.launch.py` args (already has `robot_name`,`x`,`y`,`z`) with
      `frame_prefix` and `use_sim_time`. Factor the two inline spawns in
      `vehicle_sim.launch.py` into one reusable per-vehicle include. Keep
      world/clock startup separate; preserve single-boat defaults (`robot_name=stinger`,
      empty prefix).
- [ ] Thread `prefix` through `stinger_tug.urdf.xacro` → `stinger_base` macro →
      `sensors.xacro`/`thrusters.xacro`. Prefix every `link`/`joint` `name`,
      `parent`/`child`, and plugin `link_name`/`joint_name` (`prop_joint_${id}`).
      Prefix each sensor `<topic>` and `gz_frame_id`. Expand the xacro for two
      prefixes and diff — no frame or topic string may collide.
- [ ] Regenerate `bridge.yml` per instance (or template it): `/{robot}/laser/scan`,
      imu/gps/camera likewise; thruster ROS `/{robot}/thruster_{port,stbd}/cmd_thrust`
      ↔ gz `/model/{model_name}/joint/prop_joint_{id}/cmd_thrust`; ground truth
      `/ground_truth/{robot}/odometry`. Split the `/clock` bridge into a world-level
      file started once, not per boat.
- [ ] Parameterize `imu_republisher.py` (in/out topics + `target_frame` as ROS
      params) and `localization.launch.py` (per-boat namespace, EKF/navsat topics,
      frames `{robot}/odom`,`{robot}/base_link`). One `robot_state_publisher` per
      boat; no duplicate dynamic TF edges. Keep `/tf`,`/tf_static` shared with unique
      frame IDs. Do not publish ground truth as estimated TF.
- [ ] In coop-slam: add `ros/coop_slam_ros/` with `launch/two_stingers.launch.py`
      (one world + one clock bridge, then the per-vehicle include twice) and
      `experiments/two_stingers/fleet.yaml` (per-boat model/namespace/prefix/pose).
      Add `scripts/check_two_stingers.py`: a bounded checker that times out, returns
      nonzero on failure, and writes a machine-readable pass/fail report.

**Acceptance:**

- [ ] Laser/IMU/GPS/camera arrive on `/{robot}/...` with correct per-boat header
      frames (check headers, not just topic existence).
- [ ] Each scan resolves its sensor→body TF at its own acquisition timestamp.
- [ ] Command boat 1's thrusters, then boat 2's, ROS-side and at the gz endpoint;
      only the intended endpoint reacts. Passive drift allowed; return thrust to zero.
- [ ] With localization on, each boat's EKF consumes only its own sensors and
      publishes its own `/{robot}/odometry/filtered` and `{robot}/odom`→`{robot}/base_link` TF.
- [ ] Repeat with names `alpha`/`bravo`, and with a model name that differs from its
      ROS namespace.
- [ ] Passes after two clean restarts; `ros2 launch stinger_bringup vehicle_sim.launch.py`
      still produces the original single-boat names/topics/frames.

**Pitfalls:** including the full single-boat launch twice starts two worlds.
`gz_frame_id` and plugin `joint_name` are baked into the SDF — a ROS namespace
alone won't change them. The thruster plugin binds to `prop_joint_{id}` on a
model-scoped joint, so the gz bridge topic must target the correct `/model/{model_name}/...`.

## Issue 3 — Record and replay mapping inputs

**Repository:** coop-slam. **Suggested owner:** data/ROS student.

- [ ] Create a recording configuration for scans, IMU/GPS, selected pose inputs,
      required TF/static TF, and calibration. Keep truth and control history
      separately identified; never replay command topics into live boats.
- [ ] Expose Gazebo's existing OdometryPublisher outputs through per-boat bridges.
      Stinger currently bridges `/model/stinger/odometry_with_covariance` to
      `/ground_truth/odometry`; generate the appropriate names for both models.
- [ ] Save source revisions, initial poses, clock/frame conventions, calibration,
      topic list, checksum, and artifact location alongside each finalized bag.
- [ ] Provide a replay command with one clock authority. Select recorded poses/TF
      or rerun localization, avoiding duplicate publishers for the same TF edge.
- [ ] Add a tiny analytic scan/pose fixture so mapper development can start early.

**Acceptance:** replay without Gazebo or hardware; check counts, timestamp gaps,
valid values, and scan-time transforms. Detect deliberately missing transforms.
A second student reopens and replays the finalized artifact. Keep large bags
outside Git.

## Issue 4 — Implement a pose-fed laser occupancy-grid mapper

**Repository:** coop-slam. **Suggested owner:** mapping student.

**Sequencing (follow-up to the two-boat sim):** this issue does not have to wait
for Issues 1–2 to finish. Start immediately against the analytic scan/pose
fixture from Issue 3 (build the ROS-independent grid + a unit test on a known
wall). The mapper only touches the live sim at the integration step, where it
consumes the isolated per-boat interface that Issue 2 delivers: a namespaced
`/{robot}/laser/scan` with a per-boat header frame, the static body→lidar TF,
and a timestamped boat pose (Gazebo ground-truth first, estimated later in
Issue 5). Freeze that input contract with Issue 2 so both tracks can proceed in
parallel and meet at integration.

**References:**

- `gt-bbx/gtbbx_mapping/gtbbx_mapping/occupency_grid_manager.py`: reuse the ideas
  for grid dimensions/origin, coordinate-to-cell indexing, and OccupancyGrid
  publication. The filename is spelled `occupency`; its setup.py entry uses
  `occupancy`, which needs reconciliation if running that package directly.
- [PythonRobotics lidar-to-grid example](https://atsushisakai.github.io/PythonRobotics/modules/3_mapping/lidar_to_grid_map_tutorial/lidar_to_grid_map_tutorial.html):
  reference the Bresenham ray traversal, adapting it for moving sensor origins.

**Implementation:**

- [ ] Add a small ROS-independent grid module and a ROS adapter. Inputs are
      LaserScan, the body-to-lidar transform, timestamped boat poses, resolution,
      and map bounds. Do not require the BBX perception stack.
- [ ] Interpolate the boat pose at scan time; compose the sensor mounting
      transform and place each valid laser endpoint in the map frame.
- [ ] Ray-trace free cells and update occupied endpoints, retaining unknown
      space. Define invalid/no-return handling and clamp accumulated evidence.
- [ ] Publish OccupancyGrid and save the grid, origin, resolution, configuration,
      and processed/dropped scan counts. Keep inflation separate from mapping.
- [ ] Start with an analytic fixture, then one boat's simulator poses. Verify
      pose/frame conventions at a nonzero spawn position.

**Acceptance:** known wall geometry falls within the selected cell tolerance,
including rotated boat poses and nonzero sensor offset. Delayed delivery does
not change geometry; two replays agree within a stated tolerance. Demonstrate
one wall remaining fixed in the map while the boat moves.

The BBX implementation consumes PointCloud2, uses latest TF, initializes cells
to zero, and accumulates inflated/decaying hit scores. Adapt those behaviors;
converting scans into clouds alone does not produce this occupancy baseline.
Label simulator-pose runs **known-pose mapping**.

## Issue 5 — Evaluate and combine two boats' maps

**Repository:** coop-slam. **Suggested owner:** mapping student.

- [ ] Generate one map per boat from the same simulation recording.
- [ ] Evaluate observed geometry error, coverage, dropped scans, and runtime
      against separately supplied simulator truth. Exclude unseen geometry and
      account for the other moving boat.
- [ ] Repeat with estimated poses from robot_localization or the selected MAVROS
      backend, holding scans and mapper settings fixed.
- [ ] Define transforms from each local pose frame to a common map frame. Keep
      oracle alignment and estimated/geographic alignment separately labeled.
- [ ] Integrate both boats' original scans once each into one grid; compare it
      with the individual maps. Save the configuration and numerical report.

**Acceptance:** overlapping fixed structures align; the combined map shows the
additional observed area. Removing/perturbing evaluation truth does not affect
estimated-mode mapping. Do not equate frame-name equality with geometric alignment.
This completes the simulation mapping baseline, not joint cooperative SLAM.

## Issue 6 — Validate physical Stinger sensors and control interface

**Repository:** stinger-software. **Suggested owner:** hardware student + maintainer.

- [ ] Identify actual computer, lidar, IMU, GNSS, interfaces, drivers, and source
      revisions. Record missing hardware/faults instead of assuming sim parity.
- [ ] Apply per-boat topics/frames to `sensors.launch.py` and hardware drivers.
      Record measured extrinsics, sensor rates, timestamp semantics, GNSS quality,
      and heading/axis conventions. Use wall time on hardware.
- [ ] Reproduce a short bench recording after restart and inspect localization
      against known orientations/movements.
- [ ] Identify the deployed motor/control path. `motor.py` subscribes to different
      topics than the throttle controller, and its percentage-like PWM input is
      not automatically equivalent to Gazebo thrust in newtons.
- [ ] Validate neutral, timeout, and manual stop for the chosen control path
      under existing lab procedures. Retain a validated manual-control option.

**Acceptance:** actual mapping sensor and calibration are documented, sensor data
is reproducible, and the selected control path is checked before water trials.
GPS/IMU alone do not supply the laser observations used by this mapper.

## Issue 7 — Integrate namespaced MAVROS with Stinger SITL

**Repository:** stinger-software. **Suggested owner:** vehicle student + maintainer.
**Decision gate:** use this issue if the project adopts a MAVLink autopilot backend.
MAVROS requires that endpoint; it does not turn existing ROS GPS/IMU drivers into
an autopilot. Prototype with SITL, then define the actual hardware installation.

**References:** `asdl-blueboat/asdl_blueboat_bringup/launch/bringup.launch.py`,
`launch/apm_bb.launch`, `config/mavros/config.yaml.in`, and
`asdl_blueboat_description/models/asdl_blueboat_base/simulation/gz.xacro`.

- [ ] Add per-boat FCU URL, MAVLink target ID, SITL instance/ports, and namespaced
      MAVROS frame configuration. Keep namespace, instance, and system ID distinct.
- [ ] Bind Stinger's sensors and actuators to ArduPilotPlugin with unique ports
      and Stinger-specific Rover parameters/scaling. Do not copy BlueBoat tuning.
- [ ] Choose pose/TF ownership: MAVROS or the Stinger EKF publishes the dynamic
      body transform. The BlueBoat MAVROS template enables local-position TF;
      leaving both enabled creates competing publishers.
- [ ] Ensure direct ROS thrust and autopilot actuation cannot simultaneously
      drive the same thrusters.
- [ ] Report readiness from connection identity, valid GNSS/heading, fresh local
      pose, required TF, and observed EKF origin. Do not auto-arm to pass a check.
- [ ] Document local-to-common-frame alignment. Home position and EKF origin
      are different; changing home does not align the two local pose frames.

**Acceptance:** both SITL instances connect to the intended MAVROS nodes with
isolated identities/control, usable pose streams, and one TF authority each.
Disconnect one instance and verify the other continues. Track physical autopilot
installation/calibration separately before field use.

The reference Gazebo macro contains hard-coded world/model paths and inconsistent
bridge/plugin joint paths; adapt and inspect the generated endpoints. Use unique
runtime config files and set simulation time before launching nodes.

## Issue 8 — Reproduce a map from one physical Stinger

**Repository:** coop-slam, with fixes in stinger-software.
**Suggested owner:** hardware + data + mapping students.

- [ ] Use a validated manual-control path for a short supervised route near fixed
      structures in lidar range. Record scan-plane/boat-motion limitations.
- [ ] Record scans, raw sensors, selected estimated poses, TF, calibration,
      timestamps, and source revisions onboard; finalize and check the bag.
- [ ] Run the same mapper offline with the hardware calibration and estimated
      poses. Simulator truth is not available on the physical boat.
- [ ] Compare with independently measured geometry where available; otherwise
      label results as consistency/qualitative checks, not absolute accuracy.

**Acceptance:** another student reproduces the saved map from the bag/configuration
without hardware connected. Quantify missing scans/transforms and pose uncertainty.
Autonomous waypoint control is not required for the first data-collection run.

## Issue 9 — Combine recordings from two physical Stingers

**Repository:** coop-slam. **Suggested owner:** data + mapping students, hardware support.

- [ ] Complete issue 8 on both boats with unique topic/frame identities.
- [ ] Synchronize onboard clocks, measure offset/drift, and preserve acquisition
      timestamps. Record locally on each boat to tolerate radio loss.
- [ ] Establish a shared geographic datum and heading convention; validate
      relative separation/orientation before combining observations.
- [ ] Replay the recordings on their shared timeline with one clock authority.
      Produce individual and combined maps through the issue 5 fusion interface.
- [ ] Report observed geometry/coverage, overlap consistency, missing data, and
      available independent reference measurements.

**Acceptance:** reproduce both individual maps and the combined map with recorded
clock/alignment assumptions. This completes the physical mapping baseline;
live networking and cross-robot pose optimization can follow.

## Technical references

- [MAVROS: MAVLink to ROS](https://github.com/mavlink/mavros/blob/ros2/README.md)
- [ArduPilot home versus EKF origin](https://ardupilot.org/dev/docs/mavlink-get-set-home-and-origin.html)
- [Gazebo OdometryPublisher](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1OdometryPublisher.html)
