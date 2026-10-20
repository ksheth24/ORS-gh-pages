# Cooperative mapping with two Stingers

Follow the [Stinger `multi-vehicle` README](https://github.com/gt-marine-robotics-group/stinger-software/blob/multi-vehicle/README.md) for container setup and simulation commands.

For physical tug access, follow the [remote development README](docs/remote-development/README.md) for power, Ethernet, Tailscale, and SSH setup.

| Repository | Purpose |
| --- | --- |
| [Stinger](https://github.com/gt-marine-robotics-group/stinger-software/tree/multi-vehicle) | Vehicle description, sensors, control, and localization. Use `multi-vehicle` (`a949dfd` inspected). |
| [Lyoko](https://github.gatech.edu/ASDL-Robotics/lyoko/tree/stinger-support) | Fleet simulation. Use `stinger-support` (`6057287` inspected); integration is pending #7. |
| [coop-slam](https://github.gatech.edu/ASDL-Robotics/coop-slam) | Mapping, recording, and evaluation. |
| [Qix](https://github.gatech.edu/ASDL-Robotics/qix) | ROS 2 Jazzy container environment. |

## Switching from ros-tutorial

Install the updated Stinger container instead of continuing in `ros-tutorial`. Before reinstalling, save/push changes in Qix-managed checkouts: `--reinstall` recreates the Stinger stack directory.

```sh
cd ~/mrg/stinger/stinger-software
git switch multi-vehicle
qix stack install . --reinstall
qix stack enter stinger-software
```

Retain your working GPU/noVNC flags. Inside the new container, install ROS dependencies:

```sh
cd ~/colcon_ws
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro "$ROS_DISTRO" -r -y
```

Then build and follow Stinger's [multi-boat launch instructions](https://github.com/gt-marine-robotics-group/stinger-software/blob/multi-vehicle/README.md#multi-boat-simulation).
