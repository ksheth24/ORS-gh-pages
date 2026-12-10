---
title: Cooperative Mapping with Two Stingers
---

# Cooperative Mapping with Two Stingers

Coop-SLAM combines LiDAR scans from two Stinger surface vehicles into one shared OctoMap. Each scan is placed using the pose of the boat that collected it, so both boats can contribute to the same map as they move.

## Simulation

The simulation supports two pose sources. Ground-truth mode uses poses reported by the simulator. EKF mode uses the boats' estimated poses and aligns their odometry frames at startup using simulator ground truth.

## Physical boats

Each boat runs its own onboard EKF. A ROS 2 relay forwards the second boat's scans and transforms to the mapper, with a boat-specific prefix for its topic and frames. The mapping launch takes the measured offset and heading between the two odometry origins, then combines both scan streams into one map.

[Browse the project repository](https://github.gatech.edu/ASDL-Robotics/coop-slam) · [View the physical-boat mapping implementation](https://github.gatech.edu/ASDL-Robotics/coop-slam/tree/boat-shared-mapping)
