# S1 — Make two Stinger instances independent

Ready-to-assign local issue draft. No GitHub issue has been published.

For the implementation order, proposed files, example configuration, and
mapping follow-ons, see [the implementation sequence](two-stinger-implementation.md).

## Outcome

A student can start two Stingers in one Gazebo world, command either boat
independently, and identify the source of every sensor message and TF frame.
The existing single-Stinger launch must retain its default public interfaces.
This is vehicle integration work; mapping and controller tuning follow it.

## Starting code and references

Source review on 2026-09-29; these observations have not been runtime-validated:

- Aaron's local `stinger-software`: `feat/qixstack`, commit `c9d4516`, with an
  uncommitted `qixstack.toml` change. Preserve that change. Pin the working
  environment and source revisions before development.
- [Keshav's change](https://github.com/ksheth24/stinger-software/commit/d552441f22b96636bbaed22d520b4107d5793cad)
  adds `robot_name` and x/y/z arguments, namespaces robot-state publisher, and
  spawns two models. It does not update sensor/plugin topics, bridge endpoints,
  description frame IDs, or per-robot localization. The bridge still targets
  `/model/stinger/...`, while the new models are `stinger_1` and `stinger_2`.
  Its default vehicle launch also changes from one boat to two.
- Build on the student's work by porting its spawn parameterization onto an
  agreed integration branch. Do not replace Aaron's checkout with the entire
  fork: the branches differ in qix setup, localization, and controller code.
  Omit generated `__pycache__` files. Preserve authorship of reused work.
- `~/mrg/gt-bbx/gtbbx_bringup/launch/boat.launch.py`: public
  `vehicle_namespace` argument applied to nodes.
- `~/mrg/gt-bbx/gtbbx_autonomy/launch/gtbbx_autonomy.launch.py`: scoped
  `GroupAction` plus `PushRosNamespace` for included launches. Apply the
  namespace once, avoiding names such as `/stinger_1/stinger_1/...`.
- `~/mrg/gt-bbx/gtbbx_autonomy/gtbbx_autonomy/main_tree.py`: obtains the
  effective namespace from `node.get_namespace()`.
- `~/mrg/gt-bbx/gtbbx_bringup/config/bbx_simulation_topics.yaml`: makes topics
  and frame IDs explicit. Its absolute `/bb04/...` values are a per-vehicle
  configuration, not automatically rewritten by a ROS namespace. Generate
  per-instance Stinger configuration instead of copying those literals.

## Required interface

Separate Gazebo entity identity, ROS namespace, and TF frame prefix. Expose
`model_name`, `vehicle_namespace`, `frame_prefix`, spawn x/y/z/roll/pitch/yaw,
`use_sim_time`, and `enable_localization` through the per-vehicle launch.
Retain `robot_name` as an alias if reusing the student's interface, or document
its replacement. The legacy wrapper must preserve existing names and topics;
the new fleet launch supplies explicit values for every instance.

| Interface | Boat 1 | Boat 2 |
| --- | --- | --- |
| Gazebo model | `stinger_1` | `stinger_2` |
| ROS namespace | `/stinger_1` | `/stinger_2` |
| Laser scan | `/stinger_1/laser/scan` | `/stinger_2/laser/scan` |
| IMU | `/stinger_1/imu/data` | `/stinger_2/imu/data` |
| GPS | `/stinger_1/gps/fix` | `/stinger_2/gps/fix` |
| Camera | `/stinger_1/camera_0/image_raw` | `/stinger_2/camera_0/image_raw` |
| Port thrust | `/stinger_1/thruster_port/cmd_thrust` | `/stinger_2/thruster_port/cmd_thrust` |
| Starboard thrust | `/stinger_1/thruster_stbd/cmd_thrust` | `/stinger_2/thruster_stbd/cmd_thrust` |
| Body frame | `stinger_1/base_link` | `stinger_2/base_link` |
| Laser frame | `stinger_1/lidar` | `stinger_2/lidar` |
| Estimated odometry | `/stinger_1/odometry/filtered` | `/stinger_2/odometry/filtered` |
| Odometry frame | `stinger_1/odom` | `stinger_2/odom` |
| Evaluation truth | `/ground_truth/stinger_1/odometry` | `/ground_truth/stinger_2/odometry` |

Use one shared `/tf` and `/tf_static` transport with unique robot frame IDs,
and one `/clock` bridge. Frame IDs have no leading slash. Keep truth separate
from estimated TF; do not assume both local odometry origins coincide. The
common mapping frame and inter-robot alignment are a subsequent mapping task.

## Work breakdown

1. **Inventory and design:** list every publisher, subscriber, service/action
   if used, Gazebo plugin endpoint, and frame in the launched vehicle graph.
   Record its generated name for each boat and identify intentional shared
   infrastructure. Use relative ROS topic names within a vehicle namespace;
   explicitly generate absolute names where an external API requires them.
2. **Description and spawn:** parameterize
   `stinger_description/launch/spawn.launch.py`, `urdf/stinger_tug.urdf.xacro`,
   and `models/stinger_base/`, including sensor and thruster components.
   Prefix links, joints, plugin link/joint references, and sensor message
   frames consistently. A ROS namespace alone does not rewrite these strings.
3. **Bridges and world ownership:** split the shared world/clock startup from
   per-vehicle startup in `stinger_sim/launch/sim.launch.py` and
   `stinger_sim/config/bridge.yml`. Generate a bridge configuration per model.
   Ensure thruster destinations match the actual Gazebo model and joint names,
   including any joint prefixes introduced in step 2. Avoid shared temporary
   filenames that one instance can overwrite.
4. **Bringup and localization:** parameterize
   `stinger_bringup/launch/localization.launch.py`, EKF/NavSat settings, and
   `stinger_bringup/stinger_bringup/imu_republisher.py`. Both spawn and
   localization currently create robot-state publishers; give one launch
   ownership per boat. Apply simulation time at startup to all time-dependent
   nodes. Verify NavSat's actual subscriptions: the current launch remaps
   `/imu`, while upstream documents `imu/data`; confirm the installed version.
   Ensure YAML parameter selectors still match nodes inside namespaces.
5. **Controllers:** parameterize vehicle-local `cmd_vel`, `cmd_wrench`,
   odometry, and thruster endpoints in any launched controller. Direct thrust
   is sufficient for the first demonstration; PID tuning is not required.
6. **Fleet demonstration:** in `coop-slam`, add a small ROS package installing
   a two-boat launch/config and bounded smoke check. Launch one world and two
   vehicle instances at fixed distinct poses. Keep the upstream
   `vehicle_sim.launch.py` as the single-boat wrapper. Do not include it twice.

## Acceptance: evidence required in the PR

- **Single-boat regression:** the original
  `ros2 launch stinger_bringup vehicle_sim.launch.py` starts one boat with its
  original topic and frame names. Supply the exact build/run commands.
- **Two-boat graph:** both models exist in one world, with no duplicate fully
  qualified node names, one robot-state publisher per boat, one clock bridge,
  and correct simulation-time parameters.
- **Sensor identity:** receive each required sensor stream for both boats;
  inspect header frames and timestamps, not just topic existence. No shared
  `/stinger/...` sensor or command endpoints remain in the fleet launch.
- **TF identity:** robot frame sets are disjoint; each transform edge has one
  authority. Each scan resolves to its own base frame at acquisition time.
  Truth publishers do not compete with estimated transforms. Shared `/tf`
  subscribers are expected and are not themselves a cross-talk failure.
- **Command isolation, both directions:** send a bounded port/starboard
  sequence to boat 1, then boat 2, returning commands to zero. Check intended
  Gazebo command endpoints receive it and the other endpoints do not. Confirm
  the intended boat responds. Passive drift of the other boat is allowed.
- **Non-hard-coded instance names:** repeat with `alpha` and `bravo`, changing
  launch/config only. Also inspect generated configuration with a model name
  different from its ROS namespace to catch accidental identity coupling.
- **Localization enabled:** each filter consumes only its own boat's sensors
  and produces its own odometry/TF. Estimator accuracy is a separate milestone;
  missing output or cross-boat subscriptions fail this task.
- **Repeatability:** complete two clean startup/shutdown cycles. The smoke
  check must time out and return nonzero on failure, and emit a small JSON
  report. Submit graph/TF evidence and a short bag or recording with source
  revisions; put large artifacts outside Git.

Suggested review checkpoints: (A) generated descriptions/bridges and the
single-boat regression; (B) live two-boat command/sensor isolation;
(C) namespaced localization and the reproducible fleet smoke check.

## Boundaries and follow-on work

Keep generic vehicle changes in `stinger-software`; keep experiment launch,
recording, mapping, and evaluation in `coop-slam`. Hardware driver topic/frame
parity should follow this interface, but field calibration and deployment
validation are separate work. No student is required to add ArduPilot hardware
to finish this simulation assignment.

Lyoko is optional for this task. Its local `spawn_robot.launch.py` accepts
`sitl:=none`, but `spawn_experiment.launch.py:95` forces `ardupilot` and its
default vehicle registry contains BlueBoats only. A later Lyoko adapter needs
a Stinger vehicle entry, compatible xacro namespace arguments, bridge metadata
for `urdf_bridge_builder`, compatible per-vehicle bringup, configurable SITL,
and fixed experiment poses. Do not block Stinger isolation on this adapter.

After acceptance: record/replay a deterministic run; build per-boat 2D laser
maps with oracle poses; compare with estimated poses; establish a common frame
and fuse observations centrally. Call the oracle baseline known-pose mapping.
Cooperative SLAM additionally needs shared pose estimation, cross-robot data
association/constraints, and a defined policy for correcting the map.
