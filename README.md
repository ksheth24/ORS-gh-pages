# Cooperative mapping with two Stingers

Project coordination for a two-boat mapping baseline, first in Gazebo and then
on physical Stinger boats. This repository contains the project overview and
[draft issues for the project timeline](DRAFT_ISSUES.md).

## Repositories

| Repository | Role in this project |
| --- | --- |
| [stinger-software](https://github.com/gt-marine-robotics-group/stinger-software) | Stinger models, sensor drivers, localization, and controllers. Implement vehicle namespacing and reusable bringup changes here. |
| [coop-slam](https://github.gatech.edu/ASDL-Robotics/coop-slam) | Project coordination and issue drafts. Add experiment launch, recording, mapping, and evaluation code here when implementing the corresponding issues. |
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

Gazebo ground-truth poses are the simulated boats' positions and orientations
read directly from the simulator. They let us test the mapper before evaluating
localization errors. Mapping with supplied poses is the first baseline; joint
pose estimation and cross-boat loop closures are a later cooperative-SLAM task.

## Implementation ownership

Vehicle changes go to `stinger-software`; experiment and mapping changes go to
`coop-slam`. Use the BlueBoat repositories as references, not dependencies to
copy wholesale. Agree on one Stinger integration revision and link related PRs.

The [draft issues](DRAFT_ISSUES.md) include dependencies, effort estimates,
reference files, implementation steps, and acceptance criteria. They have not
been published to GitHub. Create code folders when their implementation begins.
