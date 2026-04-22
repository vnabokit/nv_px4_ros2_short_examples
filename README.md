# PX4 ROS 2 Short Examples

Short, self-contained ROS 2 nodes demonstrating offboard drone control with PX4 SITL.

Each example lives in its own package under `src/` and can be built and run independently.

## Prerequisites

| Dependency | Version | Notes |
|---|---|---|
| ROS 2 | Humble | other distros untested |
| PX4-Autopilot | v1.14+ | source build; tested on v1.16.0-rc1 |
| Gazebo | Garden / Harmonic | launched via PX4 SITL |
| Micro XRCE-DDS Agent | latest | bridges PX4 uORB ↔ ROS 2 |
| vcstool | any | `pip install vcstool` |

> **px4_msgs version must match your PX4 firmware.**
> Edit `deps.repos` and change `version: release/1.15` to match your installed firmware before running `vcs import`.

## Workspace setup

```bash
git clone https://github.com/vnabokit/nv_px4_ros2_short_examples.git
cd nv_px4_ros2_short_examples

# pull external dependencies at the correct version
vcs import src < deps.repos

# source ROS2 variables
source /opt/ros/humble/setup.bash

# build all packages
colcon build

# source the workspace
source install/setup.bash
```

## Examples

| Package | Description |
|---|---|
| [takeoff_hold_land_2_sitl](src/takeoff_hold_land_2_sitl/README.md) | Two drones take off concurrently, hold altitude, then land and disarm |
| [two_trajects_2_sitl](src/two_trajects_2_sitl/README.md) | Two drones fly different multi-segment trajectories with yaw rotation, then land and disarm |

Each package README contains its own run instructions.