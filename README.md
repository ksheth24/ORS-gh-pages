# coop-predictive-slam

Reusable marine robotics experiments, starting with **two Stinger tugs in one
Gazebo world using stinger-software**. Simulation and analysis initially run
centrally in the existing ROS 2/qix development environment.

This repository is being repurposed from an exploratory GNN/SLAM scaffold.
The new directories contain plans and ownership notes only. The two-tug launch,
recording pipeline and mapping baseline are **not implemented yet**.

## Start here

1. [Two-Stinger milestone](experiments/two_stingers/README.md)
2. [Draft issues and student allocation](docs/issues.md)
3. Student prerequisites: [ROS Tutorial](https://github.com/gt-marine-robotics-group/ROS_Tutorial),
   especially topics, coordinate frames, simulation and localization.

Use the existing Stinger or tutorial qix stack. No new installation is needed
for this scaffold. The existing Python dependency list belongs to exploratory
code; it is not the required installation path for the Stinger milestone.

## Structure and ownership

| Directory | Responsibility |
| --- | --- |
| `experiments/two_stingers/` | Milestone; future fleet/run configuration |
| `launch/` | Future thin launch composition over vehicle software |
| `mapping/` | Future baseline and external algorithm adapters |
| `evaluation/` | Future offline metrics and reports |
| `datasets/` | Recording/replay contract; future dataset manifests |
| `tests/fixtures/` | Future tiny deterministic offline samples |
| `docs/` | Draft issues and reproduction documentation |

Descriptions, drivers, controllers and generic namespace fixes belong in
stinger-software. Reuse its worlds and meshes. Aaron and lab maintainers
coordinate upstream fixes, including qix, Lyoko and ASDL vehicle packages when
needed. Lyoko and BlueBoat software are not prerequisites for the first demo.

Keep simulator geometry, estimated maps and evaluation truth distinct.
Known-pose mapping is not SLAM. Multi-robot collection does not imply distributed
computation. No learned representation or action-conditioned world model is
selected. Simulated sensors do not establish the physical sensor inventory.

## Existing exploratory code

`common/`, `envs/`, `estimation/`, `models/`, `planning/`, `scripts/` and
`data/` remain in place. Their synthetic vessel parameters, GNN and GTSAM wrapper
are exploratory work, not a validated hardware model or the architecture of the
new pipeline. In particular, `envs/sim_marine.py` is not Gazebo.

Store bags, generated maps, results and weights outside ordinary Git history.
Commit small fixtures, configuration and manifests with checksums and artifact
locations. See [dataset conventions](datasets/README.md).
