# Draft issues

Local drafts only; no GitHub issues have been published. IDs below are local
references. Aaron and lab maintainers review upstream changes. Student numbers
designate work tracks, not assigned individuals.

| ID | Priority / milestone | Suggested owner | Repository | Depends on |
| --- | --- | --- | --- | --- |
| E1 | P0 / M1 | Aaron + student 2 | This repo; qix only if needed | None |
| S1 | P0 / M1 | Student 2 + maintainer | stinger-software | E1 for runtime checks |
| S2 | P0 / M1 | Student 2 | This repo | E1, S1 |
| D1 | P1 / M2 | Student 3 | This repo | E1; S2 only for fleet recording |
| B1 | P1 / M3 | Student 4 | This repo | D1 fixture |
| V1 | P1 / M3 | Student 4; student 3 reviews | This repo | B1; D1/S2 for integration |
| H1 | Parallel hardware work | Student 1 | stinger-software / lab docs | Lab access |
| H2 | Field interface | Student 1 + maintainer | stinger-software | H1; S1 interface |
| F1 | One-boat field mapping | Students 1 + 3 + 4 | This repo; stinger-software | H2, D1, B1 |
| M4 | Common-frame simulation mapping | Student 4 + maintainer | This repo | B1, V1, S2 recording |
| F2 | Two-boat field mapping | Students 1 + 3 + 4 | This repo; stinger-software | F1 on both boats; M4 fusion interface |

S1/S2, D1's offline fixture, and H1 can progress independently. Mapping and
evaluation start on the fixture before fleet simulation is complete.

## E1 — Capture the working Stinger development environment

**Prerequisites:** existing qix stack and read access to mounted sources.

**Deliverables:** environment manifest and reproduction note with actual source
commit/dirty state, qix revision, image identity, ROS/Gazebo versions, mounts and
working single-tug command. Agree the shared Stinger starting branch with Aaron.

**Acceptance:** a second student identifies and enters the same environment and
runs the existing single-tug simulation. Explain manifest/checkout differences
and preserve uncommitted work.

**Evidence/pitfalls:** stinger-software/qixstack.toml and
ROS_Tutorial/qixstack.toml. The audited tutorial container used a fork's answer
branch while the current manifest requested public main. Installing this repo's
Python dependencies does not create the ROS environment.

## S1 — Parameterize Stinger instances while preserving single-tug defaults

Expanded student assignment: [Stinger namespacing task](stinger-namespacing-task.md),
including the reviewed Keshav fork, gt-bbx references, and pass/fail checks.

**Prerequisites:** ROS topics/TF/xacro fundamentals; E1 for runtime checks.

**Deliverables:** upstream model name, namespace, frame prefix, spawn pose and
simulation-time arguments; per-instance sensor/thruster/truth bridges; world and
clock startup separable from robot startup. Ensure one robot-state publisher
per tug. Parameterize localization topics/frames when enabled and allow it to be
disabled for the direct-thruster demo.

**Acceptance:** two descriptions/bridge configurations share no robot frame IDs
or command endpoints; both spawn in one world. The existing
`ros2 launch stinger_bringup vehicle_sim.launch.py` retains its original default
behavior. Check consuming nodes' clock parameters at startup.

**Evidence/pitfalls:** stinger_description/launch/spawn.launch.py,
stinger_description/urdf/stinger_tug.urdf.xacro,
stinger_description/models/stinger_base/ (including sensors and thrusters),
stinger_sim/config/bridge.yml and stinger_bringup/launch/.
ROS namespaces do not rewrite Gazebo plugin topics or message frame IDs.
Current spawn and localization launches both create a robot-state publisher.
Preserve old names via defaults rather than changing tutorial expectations.

## S2 — Demonstrate two independently controlled Stingers in one world

**Prerequisites:** E1, S1; simulation-only command testing.

**Deliverables:** one small ROS package for launch/config installation; thin
two-tug launch, fixed spawn configuration and short smoke-check script. Reuse
Stinger worlds/meshes and start with direct per-tug thruster topics.

**Acceptance:** pass the checks in experiments/two_stingers/README.md after two
clean restarts. Verify command routing both ways, distinct sensor headers/TF,
one world/clock and bounded startup/cleanup. Include a short demonstration and
machine-readable pass/fail report.

**Pitfalls:** including the full single-tug launch twice starts two worlds;
global controller topics can couple vehicles. Direct thruster control avoids
making PID tuning or GNSS localization prerequisites. Distinguish passive drift
from cross-control by checking the other tug's received commands.

## D1 — Add fallback data, recording/replay and data-quality checks

**Prerequisites:** E1; neither hardware nor fleet simulation is needed for the
fixture. S2 is needed only for the later fleet recording.

**Deliverables:** tiny deterministic laser/pose fixture with separate expected
geometry; input/truth topic lists; rosbag2 recording/replay entry points; dataset
manifest and quality report. After S2, store one short accepted simulation bag
in lab storage and commit its manifest/checksum here.

**Acceptance:** check message counts, monotonic timestamps, gaps, finite values,
frames and TF at acquisition time. Detect deliberately missing transforms and
invalid timestamps. Wait for bag finalization; reopen/replay in a fresh process
without Gazebo. Preserve calibration, static TF and QoS. Use exactly one replay
clock and exclude command topics from playback.

**Pitfalls:** a bag directory is not proof of useful data. Avoid mixed wall/sim
time, missing static transforms and accidental truth inclusion. Do not put bags
in Git or wait for hardware repairs to make the analytic fixture.

## B1 — Implement a known-pose 2D laser mapping baseline

**Prerequisites:** D1 fixture and frame/time fundamentals.

**Deliverables:** minimal pose-fed laser baseline and ROS adapter, one map per
tug, saved artifacts and scan processing/drop counters. Keep numerical code
usable without ROS. Explicitly distinguish oracle and estimated pose input.
No Torch/GNN dependency is required for this baseline.

**Acceptance:** analytic obstacles fall within one configured grid cell;
delayed delivery does not move geometry. Distinguish unknown/free space and raw
geometry/inflated costs. Two replays agree within a stated numerical tolerance.
Later consume D1/S2 simulation data through the same input contract.

**Pitfalls:** Stinger supplies LaserScan; the BBX mapper expects PointCloud2,
uses latest TF and produces a hit-score grid. Do not pull in the BBX perception
stack just to reuse it. Supplied-pose mapping is not SLAM.

## V1 — Evaluate maps against independent simulator truth

**Prerequisites:** B1 and D1; S2 recording for the integrated demonstration.

**Deliverables:** offline metrics CLI, CSV/JSON and plots for observed geometry
error/coverage, dropped scans, runtime and map size. Add pose error for
independently estimated trajectories. Document truth frames, time matching,
initial offsets, observed-region masks and alignment policy.

**Acceptance:** identity and deliberately shifted analytic cases score as
expected. Exclude unseen geometry and account for the other moving tug.
Estimated-mode mapping is unchanged when evaluation truth is removed/perturbed.
Oracle runs are labeled and do not claim localization accuracy. Reproduce the
integrated report from a bag alone.

**Pitfalls:** world geometry is not the estimated map. Truth odometry can use a
different origin convention from the world. Do not hide global error through
undocumented alignment or broadcast truth into estimated TF.

## H1 — Inventory hardware and characterize one Stinger's bringup

**Prerequisites:** lab access and existing supervised hardware procedures.
Hardware work does not block the simulation milestones.

**Deliverables:** inventory/status for available tugs and four BlueBoats:
sensor model/serial, driver, firmware, topic/type/rate, frames and calibration
status. For one working Stinger, document bringup and record a short sample;
characterize heading/roll/pitch behavior and separate stabilization problems
from estimator/controller faults.

**Acceptance:** physically verify each inventory claim or mark it unknown.
Restart reproduces observed streams. Document missing sensors/repairs instead
of substituting the simulated inventory. Follow lab procedures for motors,
neutral/timeout checks and water testing.

**Evidence/pitfalls:** stinger_bringup/stinger_bringup/{imu,gps,camera,motor}.py,
localization configuration and stinger_controller/. Existing PID values and
synthetic hull assumptions are not validated hardware tuning. Identify the
actual boat and calibration used for each recorded observation.

## H2 — Match hardware to the per-boat ROS interface

**Deliverables:** parameterized hardware drivers, measured extrinsics, validated
heading/timestamps, and one documented motor command path with explicit units,
neutral, saturation, timeout, and manual stop behavior. Follow the
[field implementation guide](field-mapping.md#h2-make-hardware-obey-the-same-per-boat-interface).

**Acceptance:** the hardware produces the same mapping message types and frame
relationships as simulation after restart. Resolve the motor/controller topic
mismatch and validate force-versus-PWM conversion under existing lab procedures.
Simulation-only validation does not complete this task.

## F1 — Reproduce an offline map from one physical boat

**Deliverables:** a finalized onboard bag, boat/calibration/environment manifest,
quality report, mapper configuration, saved map, and evaluation against available
independent field references. Use the same B1 mapper with estimated poses.

**Acceptance:** another student reproduces the map without hardware connected;
missing/late measurements are quantified, playback sends no motor commands,
and the report distinguishes independent accuracy measurements from consistency
or visual inspection. Autonomous control is not required for the first recording.
See [the F1 sequence](field-mapping.md#f1-one-boat-one-recording-one-offline-map).

## M4 — Fuse two boats' observations in a common simulation map

**Deliverables:** an explicit common-frame convention, per-boat transforms into
it, and a combined map generated from original scans with each scan used once.
Keep oracle-aligned and estimated-aligned experiments separately labeled.

**Acceptance:** compare the combined map with individual maps on the same run;
report geometry error/coverage, pose/alignment assumptions, and dropped scans.
Truth removal does not affect estimated-mode mapping. Merely renaming both local
frames to map does not pass. This is supplied-pose cooperative mapping, not yet
joint cooperative SLAM.

## F2 — Reproduce common-frame mapping from two physical boats

**Deliverables:** one onboard recording per boat, unique topic/frame identities,
measured clock offset/drift, a common datum and heading convention, per-boat
maps, and an offline combined map through the M4 fusion interface.

**Acceptance:** verify a known relative separation/orientation, preserve original
timestamps under one replay clock, and reproduce the maps from the recordings.
Document network gaps, uncertainty, and available independent reference geometry.
See [the F2 sequence](field-mapping.md#f2-two-boats-in-one-geographic-frame).
