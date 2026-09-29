# From simulation to physical-boat mapping

Implementation plan, not a validated deployment procedure. Follow existing lab
procedures for bench work, propulsion tests, manual control, and water access.
Hardware inventory can start while simulation work proceeds.

## H1: inventory and establish a repeatable sensor bringup

Create `experiments/two_stingers/hardware/<boat-id>.yaml` for each boat. Record:

- Boat identity, computer/OS, ROS version, source revisions, and operator/date.
- Sensor model/serial, interface/device path, driver revision, message type,
  measured rate, acquisition-time versus receive-time timestamp behavior.
- GNSS fix/status/covariance reporting and IMU orientation/heading convention.
- Sensor-to-body transforms, calibration method/date, and units.
- Actual mapping sensor, usable range, mounting height, and field of view.
- Motor/ESC interface and current validated manual-control/stop path.
- Known faults, missing hardware, and references to calibration artifacts.

Do not put credentials in this file. Mark unknown values explicitly. GPS and IMU
alone do not provide the environmental observations required by the laser mapper.
If no suitable lidar is installed, the next task is a sensor decision; camera or
sonar mapping needs a different observation model rather than a topic rename.

The existing sensor entry point is:

```bash
ros2 launch stinger_bringup sensors.launch.py
```

Use it on the appropriate boat under the lab's bringup procedure, initially with
propulsion inactive. Inspect actual messages and rates. Reboot/restart and verify
the same devices, topics, and frames are recovered. Save a short bench recording.

## H2: make hardware obey the same per-boat interface

In `stinger-software`, extend the S1 namespace work to:

| File | Change / verification |
| --- | --- |
| `stinger_bringup/launch/sensors.launch.py` | Pass vehicle namespace, hardware parameters, frame IDs, and `use_sim_time=false`; pass the actual lidar driver's topic/frame/device arguments. |
| `stinger_bringup/stinger_bringup/imu.py` | Configure topic/frame; verify axis signs, units, calibration, timing, and earth-referenced yaw. The reviewed code estimates heading from a basic magnetometer/gyro filter; validate it on the installed mounting. |
| `stinger_bringup/stinger_bringup/gps.py` | Configure topic/frame/device; validate fix handling, timestamp semantics, covariance, and altitude convention before fusing it. The reviewed driver stamps at publication time and does not populate fix-quality/covariance fields explicitly. |
| `stinger_bringup/stinger_bringup/camera.py` | Configure topic/frame and timestamps if recorded; camera data is optional for the laser baseline. |
| Description and localization launch/config | Match measured sensor extrinsics and boat identity; verify one authority per TF edge and the expected NavSat input subscriptions. |
| `stinger_bringup/stinger_bringup/motor.py` and controller/firmware code | Select one supported actuation path; reconcile input topics, units, scaling, saturation, neutral, timeout, and shutdown behavior. |

Observed mismatch: `motor.py` subscribes to `/thrusters/left/thrust` and
`/thrusters/right/thrust`; the throttle controller publishes
`/stinger/thruster_port/cmd_thrust` and `/stinger/thruster_stbd/cmd_thrust`.
Another implementation, `stinger_controller/stinger_controller/thruster_firmware.py`,
uses the latter names. Determine which executable is actually deployed and
document the choice rather than launching competing motor drivers.

Gazebo's default thruster input is force in newtons, whereas the reviewed motor
driver maps a percentage-like value to PWM. A shared topic name does not establish
shared physical units. Calibrate an adapter or define distinct interfaces.

Validate manual stop and stale-command behavior before propulsion trials. A ROS
shutdown callback alone does not handle a crashed process or lost network. Keep
the already validated manual-control path available for initial data collection.
Do not use simulation command sequences on live hardware without this validation.

No ArduPilot purchase is required to implement ROS sensor fusion or mapping.
If an autopilot is adopted later, it becomes a separate control/localization
backend and must still satisfy the mapping input contract.

## F1: one boat, one recording, one offline map

1. **Choose observable geometry.** Use a short supervised route near fixed
   structures within the actual lidar range. Record water/boat motion and
   visibility. A horizontal 2D scanner maps surfaces intersecting its scan plane,
   not the lake floor. Start in conditions where the planar approximation is
   reasonable; flag scans affected by substantial roll/pitch.
2. **Validate localization.** Check stationary GNSS scatter, heading at known
   orientations, and a short movement against measured direction/distance.
   Record failures and uncertainty instead of treating filtered output as truth.
   Verify magnetic declination, axis/heading convention, and calibration for the
   site. Do not zero each boat's yaw independently and assume common alignment.
3. **Record onboard.** Capture scan, raw IMU/GNSS, selected pose estimate, required
   TF/static TF, diagnostics, and calibration. Use the D1 manifest contract and
   record enough raw data to rerun localization. Put control history in a
   separate provenance group, excluded from playback.
4. **Check the bag.** Finalize and reopen it. Check message counts/rates,
   timestamps/gaps, finite values, GNSS validity, sensor frames, and transforms
   at scan time. Note sensors whose timestamps represent reception rather than
   acquisition, including measured/estimated latency.
5. **Replay offline.** Disconnect from vehicle command routing; use one replay
   clock. Select recorded poses or rerun the estimator from raw observations,
   ensuring no duplicate TF authorities. Use estimated pose mode; simulator
   truth is unavailable on the boat.
6. **Run the same mapper.** Change input topics, calibration, and pose source,
   not the occupancy-grid algorithm. Save map metadata, processed/dropped scan
   counts, and runtime. Repeat replay and compare results.
7. **Evaluate honestly.** Compare against independently measured/surveyed
   landmarks or structure where available. Otherwise report consistency and
   qualitative observations, not absolute map/pose accuracy. Keep any evaluation
   alignment out of mapper inputs, and report it separately.

F1 passes when a second student reproduces the map from the finalized bag and
configuration without connecting to a boat. Autonomous waypoint following and
live map transmission are not prerequisites for this offline baseline.

## F2: two boats in one geographic frame

Give both boats the S1 identities (`stinger_1`, `stinger_2`, or configured names),
including unique TF frames, driver topics, localization outputs, and command
endpoints. Verify discovery/network settings and topic ownership on the actual
deployment network before relying on a central subscriber.

Synchronize onboard clocks using the lab's supported time source, measure the
remaining offset/drift, and record the result. Preserve acquisition timestamps;
receiving both streams on one laptop does not synchronize their measurements.
Choose acceptable timing error from boat speed and the required map precision.

Define a shared geographic datum and heading convention, then compute the
transform from each boat's local pose frame into it. Validate this with a known
relative separation/orientation before attempting map fusion. Document GNSS and
heading uncertainty; assigning the same frame name to independent origins does
not align them. Avoid creating a second TF parent for either body frame.

Record independently on each boat so radio loss does not lose the experiment.
Initially combine bags offline using their original synchronized timeline;
normalize playback under one clock authority. Generate per-boat maps and a
combined map from original observations, processing each observation once.
Compare overlap, observed-geometry error/coverage, and dropped-data counts.

F2 passes when both individual maps and the common-frame combined map can be
reproduced, with measured clock offsets and alignment assumptions documented.
Live central mapping follows this offline result. Joint pose correction through
cross-boat matches belongs to the subsequent cooperative-SLAM milestone.

## Source references

- [Gazebo thruster command units](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1Thruster.html)
- [GPS, heading, and local/global estimation](https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ros2/doc/integrating_gps.rst)
- [MAVROS role as a MAVLink bridge](https://github.com/mavlink/mavros/blob/ros2/README.md)
- [Recording and manifest contract](../datasets/README.md)
- [Simulation implementation sequence](two-stinger-implementation.md)
