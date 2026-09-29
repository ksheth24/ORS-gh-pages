# Cooperative SLAM

Start here for the MRG **two-Stinger mapping baseline**: learn the development
stack, run two independently controlled boats in Gazebo, and build a mapping
pipeline that can also process recordings from the physical boats.

This repository connects vehicle software, simulation, datasets, and evaluation.
The first baseline runs centrally on one workstation. Vehicle descriptions,
drivers, and controllers stay in `stinger-software`.

**Current status:** the two-boat integration, recording pipeline, and mapping
baseline are planned, not implemented. Existing Python experiments are an
exploratory scaffold. The documentation below defines the work and its acceptance
criteria; it does not claim the fleet or field system is already working.

## Start here

1. Complete the [ROS Tutorial](https://github.com/gt-marine-robotics-group/ROS_Tutorial)
   sections on topics, coordinate frames, simulation, and localization.
2. [Identify your environment and run one simulated boat](#development-environment).
3. Choose your work from the [student tasks](docs/issues.md). Start namespacing
   with the [S1 assignment](docs/stinger-namespacing-task.md).
4. Follow the [simulation milestones](#mapping-baseline-in-simulation) or the
   [physical-boat milestones](#mapping-baseline-on-the-physical-boats).
5. Use the [file-by-file implementation guide](docs/two-stinger-implementation.md)
   for source changes and the [field implementation guide](docs/field-mapping.md)
   for the simulation-to-hardware transition.

## Repositories and software stack

You do not need to clone every repository in ASDL-Robotics. For the first
simulation milestone, work in **coop-slam + stinger-software**, using the existing
qix environment. The tutorial stack may already contain a Stinger checkout.

| Repository | What it does | When you need it |
| --- | --- | --- |
| [coop-slam](https://github.gatech.edu/ASDL-Robotics/coop-slam) | Owns the two-boat experiment, recording/replay contract, mapping baseline, and evaluation. This is the project's student landing page. | Required; edit experiment and mapping code here. |
| [stinger-software](https://github.com/gt-marine-robotics-group/stinger-software) | Provides Stinger descriptions, Gazebo models, sensor drivers, localization, and motor/controller code. Multi-instance fixes belong here. | Required; use the agreed integration revision described below. |
| [qix](https://github.gatech.edu/ASDL-Robotics/qix) | Creates the development environment and installs dependencies from a stack configuration. It is tooling, not the mapping algorithm. | Required environment tooling; use an existing stack when available. |
| [ROS_Tutorial](https://github.com/gt-marine-robotics-group/ROS_Tutorial) | Teaches the ROS interfaces used by the boat and provides a tutorial qix stack. Its dependency configuration may select a different Stinger checkout. | Prerequisite/reference; no tutorial code is required by the mapper. |
| [gt-bbx](https://github.gatech.edu/ASDL-Robotics/gt-bbx) | Contains BlueBoat application software and examples of namespaced launch and explicit topic/frame configuration. Its perception and MAVROS interfaces differ from Stinger's. | Reference for namespacing; not a dependency of the first Stinger baseline. |
| [Lyoko](https://github.gatech.edu/ASDL-Robotics/lyoko) | Composes configurable multi-vehicle Gazebo experiments. Stinger needs a vehicle adapter before it can use this path. | Optional follow-on; the first fleet launch uses existing Stinger packages. |

The repositories span **github.gatech.edu** and **github.com**. Authenticate to
both hosts as needed. Access to a landing page does not grant access to its
dependencies; report the exact repository URL if access is missing.

### Which Stinger fork or branch?

Use one agreed integration revision for the shared baseline. Student forks are
contribution sources, not separate undocumented setup requirements.

Source review on **2026-09-29** found:

- Aaron's [feat/qixstack branch](https://github.com/aaron2002wu/stinger-software/tree/feat/qixstack)
  at `c9d4516` contains the reviewed Jazzy environment and vehicle stack. The
  reviewed checkout also had a local qix configuration change. This is a source
  reference, not yet a clean-machine validated release.
- Keshav's [two-model spawn change](https://github.com/ksheth24/stinger-software/commit/d552441f22b96636bbaed22d520b4107d5793cad)
  adds separate model names and poses. Sensor topics, TF frames, bridges, and
  localization still need instance isolation. Port the useful spawn changes
  onto the agreed integration branch with attribution.
- The tutorial manifest selects public Stinger `main`; that is not a guarantee
  it matches the reviewed development checkout.

**E1's first deliverable is the shared environment record:** create
`experiments/two_stingers/environment.md` with repository URLs/revisions, dirty
state or reproducible patches, qix revision, image identity, ROS/Gazebo versions,
mounts, build commands, and a verified single-boat launch. A second student must
reproduce it before it is described as the supported setup.

## Development environment

For an existing setup, enter the stack that actually contains your Stinger
checkout. These are host-side commands; choose the installed stack:

```bash
qix stack enter stinger-software
# Or, if you are using the existing tutorial stack:
qix stack enter ros-tutorial
```

Inside its ROS shell, identify the installed package and start the existing
single-boat simulation:

```bash
printenv ROS_DISTRO
ros2 pkg prefix stinger_bringup
ros2 launch stinger_bringup vehicle_sim.launch.py
```

In a second shell in the same environment, inspect the available streams:

```bash
ros2 topic list
ros2 topic info /stinger/laser/scan --verbose
ros2 topic echo /stinger/laser/scan --once --field header
```

Record which source checkout the package was built from, the model's presence,
and actual sensor messages. A topic name without messages is not a passing run.
Check mounted source paths before editing so you rebuild the checkout you intend.

For a new machine, use the [qix setup instructions](https://github.gatech.edu/ASDL-Robotics/qix)
and the integration revision selected in E1. The existing install pattern is
`qix stack install <path-to-stack-directory>`; that directory must contain the
chosen `qixstack.toml`. OS-specific container setup belongs in the qix guide.

The reviewed qix configuration uses **ROS 2 Jazzy**; Stinger's older `INSTALL.md`
mentions Humble. Follow the recorded environment rather than mixing both sets
of instructions. Installing this repository's exploratory Python dependencies
does not create the ROS/Gazebo workspace. No two-boat launch command exists yet.

## Mapping baseline in simulation

Each row is a deliverable with evidence for review. The namespacing assignment
and implementation guide identify the exact launch, xacro, bridge, and Python
files to change.

| Step | Concrete work and location | Done when |
| --- | --- | --- |
| **1. Reproduce one boat — E1** | Record the environment and working source revision in `experiments/two_stingers/`. | Another student can start the same boat and receive its scans after restart. |
| **2. Parameterize Stinger — S1** | In `stinger-software`, add model name, namespace, frame prefix, pose, clock, and optional-localization arguments; update descriptions, sensor headers, bridges, and controllers together. | Generated instance names are disjoint and the original single-boat command retains its public interfaces. |
| **3. Launch and check two boats — S2** | In this repo, install a thin fleet launch and bounded isolation checker; start one world, one clock bridge, and one robot-state publisher per boat. | Commands route independently in both directions; scans/TF identify their boat; the check passes with `stinger_1/stinger_2` and `alpha/bravo` after clean restarts. |
| **4. Record and replay — D1** | Add explicit recording topic lists, a dataset manifest, and replay entry points in `datasets/` and the ROS adapters. Also create a tiny analytic fixture. | A finalized bag replays without Gazebo, with acquisition-time transforms, one clock authority, and no command playback. |
| **5. Map with supplied poses — B1** | In `mapping/`, implement a 2D laser occupancy grid and thin ROS adapter. Start with analytic poses, then explicit simulator-truth poses; save one map per boat. | Known fixture geometry is correct within the configured cell tolerance, unknown/free space differ, and repeated replay agrees. Label this known-pose mapping. |
| **6. Evaluate and use estimated poses — V1** | In `evaluation/`, score observed geometry/coverage and timing. Run the same mapper using per-boat localization estimates. | Results quantify the change from oracle to estimated poses; estimated-mode maps do not change when evaluation truth is removed. |
| **7. Combine observations — M4** | Define transforms from each boat's local pose frame to a common map frame; integrate each boat's original scans into one grid. | The two-boat map is evaluated against the individual maps using the same recording, with alignment and uncertainty documented. |

A ROS namespace does not rewrite TF frame strings, absolute topics, or Gazebo
plugin endpoints. Generate all of those explicitly. Copying gt-bbx's literal
`/bb04/...` topic configuration would not create independent Stinger instances.

Use static, observable geometry for the first runs. Keep simulator geometry and
evaluation truth outside estimated-mode mapper inputs. Establish the truth
pose origin at a nonzero spawn pose instead of assuming it matches world
coordinates. Account for the other moving boat in evaluation.

**Work can proceed in parallel:** the mapping student can use D1's tiny fixture
while the vehicle student implements S1/S2. Field inventory can also begin before
the fleet simulation is ready.

## Mapping baseline on the physical boats

Use the same scan + extrinsics + timestamped-pose input contract as simulation.
Begin with offline mapping from a recorded run, then add live operation after
the recording and estimator are reliable. See the
[field implementation guide](docs/field-mapping.md) for files and acceptance checks.

| Step | Concrete work and location | Done when |
| --- | --- | --- |
| **1. Inventory one boat — H1** | Record the installed computer, GNSS, IMU, mapping sensor, drivers, device identities, mounting transforms, and condition. | Every claimed sensor is physically verified or marked missing; a boat-specific configuration is recorded. |
| **2. Match the ROS interface — H2** | Parameterize hardware driver topics/frames in `stinger-software`; configure lidar and localization; select one motor command path with documented units. | The boat produces the same message types and frame relationships as the sim adapter, with valid timestamps, heading, and calibrated extrinsics. Motor neutral, timeout, and manual stop behavior have been checked under lab procedures. |
| **3. Record one controlled run — F1** | Capture onboard observations/poses/TF, calibration, and a manifest. Use a short supervised route near observable fixed geometry. | A bag passes data-quality checks and produces a repeatable offline map with the same mapper, without hardware connected. |
| **4. Compare with field references — F1** | Record independent surveyed/measured reference geometry where available; report scan consistency and uncertainty otherwise. | The report distinguishes measured accuracy from visual plausibility and identifies localization or mapping failures. |
| **5. Repeat with two boats — F2** | Configure unique identities, measure clock offsets, establish a common datum/heading convention, and record locally on both boats. | Each bag maps separately, and combined observations align in a documented common frame; network gaps do not erase the onboard record. |

GPS and IMU provide localization inputs; mapping geometry also needs a sensor
such as the laser scanner used by this baseline. Verify it is actually installed
and useful at the intended range. The simulated sensor inventory is not evidence
of the physical boat's equipment. This 2D baseline maps structures intersecting
the scan plane, not underwater bathymetry.

Stinger's direct ROS sensor/motor path does **not require MAVROS or an ArduPilot
controller**. An autopilot is a separate vehicle-control choice. The current
hardware code still needs validation: `motor.py` listens on different topics
from the throttle controller, and simulator force commands must not be assumed
to be calibrated hardware motor commands. Start data collection with an existing
validated manual-control path while repairing that integration.

## Lyoko and cooperative SLAM follow-ons

Lyoko integration can follow the working fleet interface: register Stinger,
provide compatible xacro/bridge/bringup interfaces, and preserve explicit poses
and `sitl: none`. The reviewed experiment launcher currently forces ArduPilot;
the adapter must remove that assumption for Stingers. See
[the Lyoko implementation steps](docs/two-stinger-implementation.md#6-separate-follow-on-lyoko-adapter).

Combining observations with supplied poses is cooperative mapping. Cooperative
SLAM additionally needs per-boat motion constraints, validated cross-boat
matches, joint pose estimation, and map updates after pose corrections. Start
centrally; distributed execution and learned mapping are later choices.

## Code ownership and contributions

| Change | Repository / location |
| --- | --- |
| Models, drivers, controllers, reusable namespace fixes | `stinger-software` |
| Fleet configuration and launch composition | This repo: `experiments/`, `launch/`, proposed ROS package |
| Recording/replay contracts and manifests | This repo: `datasets/` |
| Numerical mapping and algorithm adapters | This repo: `mapping/` |
| Metrics and independent truth evaluation | This repo: `evaluation/` |
| Tiny deterministic samples | This repo: `tests/fixtures/` |
| Shared simulation orchestration changes | `lyoko`, coordinated with its maintainers |
| Environment tooling changes | `qix`, only when a tooling change is needed |

Open each implementation PR in the repository that owns the change. Link related
cross-repository PRs and record the tested combination of revisions. Include
build/run instructions and pass/fail evidence. Aaron and the relevant lab
maintainers coordinate the shared starting branch and upstream reviews.

The [student task list](docs/issues.md) contains local drafts, not published
GitHub issues. Student numbers denote work tracks until people are assigned.

Store bags, generated maps, reports, and weights outside ordinary Git history.
Commit small configurations, fixtures, and manifests with checksums and artifact
locations; see [dataset conventions](datasets/README.md).

## Existing exploratory code

`common/`, `envs/`, `estimation/`, `models/`, `planning/`, `scripts/`, and `data/`
contain earlier synthetic experiments. Their vessel parameters, GNN, and GTSAM
wrapper are not validated hardware models or a completed baseline. In particular,
`envs/sim_marine.py` is not Gazebo. The initial laser mapper needs no learned model.
