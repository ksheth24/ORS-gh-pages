# Simulation development

**Edit code and run Git on the host. Build and run ROS inside Qix.** The host is the machine running Docker; for remote development, edit files on the lab machine over SSH.

## Host and container workflow

| Repository | Host path | Container path |
| --- | --- | --- |
| coop-slam | `~/mrg/coop-slam` | `~/colcon_ws/src/coop-slam` |
| Stinger | `~/mrg/stinger/stinger-software` | `~/colcon_ws/src/stinger-software` |

On the host, create a branch in the repository you will change:

```sh
cd ~/mrg/coop-slam
git switch -c feat/my-task
```

Edit that checkout with your editor. Its bind mount makes saved edits available inside Qix. Keep Git credentials on the host; no container SSH setup is needed. Mounted source survives container rebuilds; files stored only inside the container may be lost.

## Container setup (mentor)

Use Stinger's `multi-vehicle` branch (inspected at `034f8c9`). Record the machine, tested SHA, Qix configuration, and image after a successful run. This guide has not yet been validated in ROS/Gazebo.

1. Open Stinger's `qixstack.toml` on the host.
2. Add this entry to its existing `[container].mounts` array. Adjust `source` to the host's coop-slam path:

```toml
{ source="$HOME/mrg/coop-slam", target="/home/stinger-software/colcon_ws/src/coop-slam" }
```

3. Install from the Stinger checkout:

```sh
cd ~/mrg/stinger/stinger-software
qix stack install .
```

For an existing container, save your work and use `qix stack install . --rebuild` to apply the mount. Retain the working GPU/noVNC options and existing mounts.

## 1. Enter and build

On the host:

```sh
cd ~/mrg/stinger/stinger-software
git branch --show-current
git rev-parse HEAD
qix stack enter stinger-software
```

Inside the container:

```sh
cd ~/colcon_ws
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=41
colcon list
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro "$ROS_DISTRO" -r -y
colcon build --symlink-install
source install/setup.bash
```

Expected: `colcon list` includes `stinger_bringup`, `coop_slam_bringup`, and `coop_slam_mapping`. Missing coop-slam packages: check the mount and checkout. Always build from `~/colcon_ws`.

If rosdep requests initialization, run `sudo rosdep init` once, then retry `rosdep update`. If the command is missing, add `python3-rosdep` to the Qix apt dependencies and rebuild the container. Resolve dependency errors before building; rerun `rosdep install` after adding dependencies to `package.xml`.

Use the mentor's assigned domain instead of `41`. All terminals sharing a simulation need the same domain; independent simulations need different domains.

## 2. Prepare each additional terminal

On the host:

```sh
qix stack enter stinger-software
```

Inside the container:

```sh
cd ~/colcon_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=41
```

## 3. Make and run an edit

In Terminal 1:

```sh
ros2 launch coop_slam_bringup development.launch.py
```

Expected: `/mapping_smoke` logs a message every two seconds. In Terminal 2:

```sh
ros2 node info /mapping_smoke
ros2 param get /mapping_smoke message
```

1. Open `coop_slam_bringup/config/development.yaml` on the host.
2. Change `message` and save.
3. Stop Terminal 1 with Ctrl-C, then rebuild and relaunch:

```sh
colcon build --packages-select coop_slam_mapping coop_slam_bringup --symlink-install
source install/setup.bash
ros2 launch coop_slam_bringup development.launch.py
```

Expected: your edited message appears. This exercise runs without Gazebo.

| To change | Open in coop-slam |
| --- | --- |
| Node behavior | `coop_slam_mapping/coop_slam_mapping/smoke.py` |
| Executable registration | `coop_slam_mapping/setup.py`: `console_scripts` |
| ROS dependencies | The package's `package.xml` |
| Launch / configuration | `coop_slam_bringup/launch/` / `coop_slam_bringup/config/` |

For a new node, add `<module>.py` beside `smoke.py` and register `<executable> = coop_slam_mapping.<module>:main` in `setup.py`. Rebuild, source, then run `ros2 run coop_slam_mapping <executable>`.

## 4. Run and inspect Gazebo

In Terminal 1, stop the starter launch with Ctrl-C, then run:

```sh
ros2 launch stinger_bringup vehicle_sim.launch.py
```

At `034f8c9`, this launch starts one boat; the two-boat fleet launch remains to be confirmed. In Terminal 2:

```sh
ros2 node list
ros2 topic list -t
ros2 topic info -v /stinger/laser/scan
timeout 5s ros2 topic echo /stinger/laser/scan --once --field header --qos-reliability best_effort
timeout 5s ros2 topic echo /clock --once
```

Replace `/stinger/laser/scan` if the working branch uses another scan topic. Expected: a scan header and clock message. A timeout means no message was received.

Inspect TF:

```sh
cd /tmp
ros2 run tf2_tools view_frames
```

Open the generated PDF; find the scan's `frame_id`. If the tool is missing, add `ros-jazzy-tf2-tools` to the Qix apt dependencies and rebuild the container.

Two spawned models do not prove sensor/TF/command isolation. Record actual topic names and frame IDs. Keep vehicle fixes in `stinger-software`; rebuild the full workspace after those changes. For coop-slam nodes running with Gazebo, set `use_sim_time:=true`.

## 5. Run and visualize a mapping backend

Keep the simulation and its ground-truth odometry publisher running. In one additional terminal, start exactly one backend; `mapping.launch.py` starts the shared ground-truth TF publishers and selects only the requested backend:

```sh
ros2 launch coop_slam_bringup mapping.launch.py backend:=nav2
```

To switch to OctoMap, stop the Nav2 launch with Ctrl-C before starting the other backend:

```sh
ros2 launch coop_slam_bringup mapping.launch.py backend:=octomap
```

The selector opens RViz with the Fixed Frame set to `map` and displays for `/baseline/map`, `/stinger/laser/scan`, `/baseline/scan_cloud`, and TF. The map topic is shared by both backends, so keep only one mapping launch active while viewing it. Check `ros2 topic list -t` if the simulation uses a different scan topic.

### Initial OctoMap observations

During an initial live Gazebo run, OctoMap handled revisiting an obstacle well: the obstacle remained represented when the vehicle returned to observe it. In open areas, the RViz map showed substantial speckled/noisy occupied-looking cells, including scattered points away from the main obstacle. This is a visual observation from one run, not yet a controlled or bag-replay comparison, and the cause has not been determined.

When repeating the test, record the route and OctoMap settings, and check whether the speckling appears in the projected `/baseline/map`, the `/baseline/scan_cloud`, or both. Compare a fresh run and a replay of the same scans/ground-truth data before deciding whether this is repeatable. Keep this as an observed limitation; do not infer a cause or change configuration based on the screenshot alone.

## 6. Record and replay scans

With Gazebo running, in Terminal 2:

```sh
mkdir -p ~/bags
ros2 bag record -o ~/bags/scan_01 /stinger/laser/scan
```

Use the confirmed scan topic. After 30 seconds, press Ctrl-C:

```sh
ros2 bag info ~/bags/scan_01
```

Expected: LaserScan messages and a nonzero count. Stop Gazebo, then replay:

```sh
ros2 bag play ~/bags/scan_01 --clock
```

In another terminal, repeat the scan echo from step 4. Expected: scans without Gazebo. This first bag contains scans only; pose and TF recording come next. Keep bags outside Git; include their location, source SHA, topic, frame ID, and replay command in the PR.

## Before requesting review

On the host, review and commit your tested changes. Example for the YAML exercise:

```sh
cd ~/mrg/coop-slam
git status
git diff
git add coop_slam_bringup/config/development.yaml
git diff --cached
git commit -m "Update development message"
git push -u origin HEAD
```

Replace the staged path and commit message with your task's files and result. `origin` must be a repository you can push to; check with `git remote -v`. Open a pull request to the owning repository's agreed base branch.

- Run `git diff --check` in the repository you changed.
- Include build/run commands and output proving the result.
- Have another student repeat your commands.

Mentor: fill the package maintainer/license placeholders before merging.
