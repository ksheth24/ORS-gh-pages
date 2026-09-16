# Mapping adapters

Reserved for implementations and adapters; no baseline is implemented.

Start with timestamped sensor_msgs/LaserScan, extrinsics and an explicit pose
source. Produce separate maps per tug. Keep numerical code independent of Gazebo,
vehicle drivers and truth-file access.

Use a simple known-pose laser baseline. Distinguish unseen space from free space,
raw geometry from inflated costs, and pose estimation from map accumulation.
External algorithms can retain native map formats; add exports only for actual
evaluation needs. The older models/ directory contains exploratory GNN code.
