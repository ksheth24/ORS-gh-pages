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
| 1 | Reproduce the current two-Stinger simulation | coop-slam | — | 0.5–1 day | Independent boats |
| 2 | Isolate Stinger topics, frames, and control | stinger-software + linked coop-slam PR | 1 | 2–4 days | Independent boats |
| 3 | Record and replay mapping inputs | coop-slam | 1; 2 for fleet bag | 1–2 days | Simulation map |
| 4 | Implement a pose-fed laser occupancy-grid mapper | coop-slam | Analytic fixture; 3 for integration | 2–4 days | Simulation map |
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

## Issue 1 — Reproduce the current two-Stinger simulation

**Repository:** coop-slam. **Suggested owner:** student who implemented spawning.

The existing [two-model spawn change](https://github.com/ksheth24/stinger-software/commit/d552441f22b96636bbaed22d520b4107d5793cad)
creates distinct models and namespaces robot-description publishers. Establish
what works before extending it.

- [ ] Record repository URLs/SHAs, local changes, qix/image identity, ROS/Gazebo
      versions, mounted source paths, and exact build/launch commands.
- [ ] Run the student's branch and show both boats. Inspect scans, frames, and
      command routes; distinguish verified behavior from remaining work.
- [ ] Agree on the integration branch that combines spawn changes with the
      working development environment. Preserve contribution authorship.
- [ ] Confirm `ros2 pkg prefix stinger_bringup` resolves to the intended build.

**Acceptance:** another student reproduces the launch after restart and can
identify the boat responsible for each observed stream or document its collision.
Attach the run instructions and source revisions to the issue/PR.

## Issue 2 — Isolate Stinger topics, frames, and control

**Repository:** stinger-software; fleet launch/checker in a linked coop-slam PR.
**Suggested owner:** student who implemented spawning.

Continue the existing spawn work. Changing model/node names does not change
sensor frame strings, absolute topic names, or Gazebo plugin endpoints.

**Read these files first:**

- `asdl-blueboat/asdl_blueboat_description/urdf/asdl_blueboat.urdf.xacro`:
  follow the namespace into links, joints, and macro arguments.
- `asdl-blueboat/asdl_blueboat_bringup/launch/bringup.launch.py`:
  resolve configuration and apply `GroupAction` + `PushRosNamespace` once.
- `asdl-blueboat-ext/asdl_blueboat_ext_bringup/asdl_blueboat_ext_bringup/load_lidar_config.py`:
  see `patch_runtime_params`, which explicitly sets the sensor `frame_id`.

**Implementation:**

- [ ] Add a per-vehicle launch with model name, ROS namespace, frame prefix,
      spawn pose, simulation time, and optional localization. Keep world/clock
      startup separate and preserve the original single-boat launch interfaces.
- [ ] Update `stinger_description/urdf/stinger_tug.urdf.xacro`,
      `models/stinger_base/stinger_base.xacro`, and `components/sensors.xacro`
      and `components/thrusters.xacro`. Pass names through macros and update
      links/joints, plugin references, sensor topics, and sensor header frames.
- [ ] Generate per-boat entries from `stinger_sim/config/bridge.yml`. Match
      each thruster destination to its actual Gazebo model/plugin namespace and
      joint name. Give each boat its own ground-truth odometry topic.
- [ ] Parameterize localization, `imu_republisher.py`, and controller endpoints.
      Use one robot-state publisher per boat; avoid duplicate dynamic TF edges.
- [ ] Add a fleet launch in coop-slam: one world/clock, two vehicle instances at
      fixed poses. Add a bounded checker with a machine-readable pass/fail result.

**Acceptance:**

- [ ] Separate laser, IMU, GPS, and camera streams have correct per-boat headers.
- [ ] Each scan resolves to its own body frame at acquisition time.
- [ ] Commands reach only the intended Gazebo endpoints, tested both ways;
      passive drift of the other boat is allowed. Return commands to zero.
- [ ] Per-boat localization consumes only its own sensors and publishes separate poses.
- [ ] Repeat with alpha/bravo, and with a model name different from its ROS namespace.
- [ ] Pass after two clean restarts; preserve the original single-boat command.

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
