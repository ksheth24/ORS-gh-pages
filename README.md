# Cooperative mapping with two Stingers

Project coordination for a two-boat mapping baseline, first in Gazebo and then on physical Stinger boats.

Use the [simulation development guide](SIM_DEV_GUIDE.md) for container setup, build/run commands, and the first edit/build/run exercise.

## Repositories

| Repository | Role in this project |
| --- | --- |
| [stinger-software](https://github.com/gt-marine-robotics-group/stinger-software) | Stinger models, sensor drivers, localization, and controllers. Implement vehicle namespacing and reusable bringup changes here. |
| [coop-slam](https://github.gatech.edu/ASDL-Robotics/coop-slam) | Project coordination, experiment launch, recording, mapping, and evaluation. The starter packages below provide the development workflow. |
| [qix](https://github.gatech.edu/ASDL-Robotics/qix) | Builds the ROS development environment from the selected stack configuration. Use the existing environment and record the tested source revisions. |
| [asdl-blueboat](https://github.gatech.edu/ASDL-Robotics/asdl-blueboat) | Primary reference for namespaced vehicle descriptions, Gazebo plugins, and per-boat MAVROS configuration. Adapt its patterns to Stinger's sensors and actuators. |
| [asdl-blueboat-ext](https://github.gatech.edu/ASDL-Robotics/asdl-blueboat-ext) | Reference for passing vehicle configuration into hardware drivers and explicitly setting sensor frame IDs. |
| [gt-bbx](https://github.gatech.edu/ASDL-Robotics/gt-bbx) | Reference for application launch and occupancy-grid message construction. Its point-cloud hit-score mapper needs adaptation for Stinger laser scans and free-space mapping. |
| [Lyoko](https://github.gatech.edu/ASDL-Robotics/lyoko) | Multi-vehicle simulation orchestration. A Stinger adapter is a later integration task; it is not required for the first mapping demonstration. |
| [ROS_Tutorial](https://github.com/gt-marine-robotics-group/ROS_Tutorial) | Background exercises for ROS topics, TF, simulation, and localization. |

## Milestones

1. **Independent simulated boats:** build on the existing two-model spawn;
   separate sensor topics, frame IDs, bridges, and commands.
2. **Reproducible simulation map:** record scans and Gazebo ground-truth poses,
   build a laser occupancy grid, then compare with estimated poses and combine
   both boats' observations.
3. **Physical-boat baseline:** validate the installed sensors and pose source,
   record one boat, then align and combine recordings from two boats.

Gazebo ground-truth poses are the simulated boats' positions and orientations read directly from the simulator. They let us test the mapper before evaluating localization errors. Mapping with supplied poses is the first baseline; joint pose estimation and cross-boat loop closures are a later cooperative-SLAM task.

## Development packages

| Package | Add here |
| --- | --- |
| [coop_slam_bringup](coop_slam_bringup) | Experiment/recording launch files and YAML configuration. |
| [coop_slam_mapping](coop_slam_mapping) | Mapping nodes; `smoke.py` is the runnable starter. |

## Build and run

Complete the guide's [container setup](SIM_DEV_GUIDE.md#container-setup-mentor). On the host:

```sh
qix stack enter stinger-software
```

Inside the container:

```sh
cd ~/colcon_ws
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro "$ROS_DISTRO" -r -y
colcon build --packages-select coop_slam_mapping coop_slam_bringup --symlink-install
source install/setup.bash
ros2 launch coop_slam_bringup development.launch.py
```

Expected: `/mapping_smoke` logs a message every two seconds. Follow the guide to edit its YAML, run Gazebo, and record/replay scans.

## Versions

| Component | Current target |
| --- | --- |
| Environment | ROS 2 Jazzy through the Stinger Qix stack |
| Stinger source | `multi-vehicle`, inspected at `034f8c9` |

ROS/Gazebo validation is pending. Record the tested commit SHA and container image after a successful run; a branch name is not a version pin.
