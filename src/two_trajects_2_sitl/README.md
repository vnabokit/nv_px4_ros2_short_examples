> Created with [Claude Code](https://claude.ai/code)

# two_trajects_2_sitl

ROS 2 node that flies two PX4 SITL drones concurrently along different trajectories in offboard mode.

## What it does

Both drones take off simultaneously, face North, then follow independent paths:

| Drone | Namespace | Altitude | Trajectory |
|-------|-----------|----------|------------|
| 0 | *(default)* | 2 m | rotate left 90° → fly 3 m West → rotate right 90° → fly 2 m North → land |
| 1 | `px4_1` | 4 m | fly 2 m North → rotate left 90° → fly 3 m West → land |

Altitude separation (2 m vs 4 m) prevents collision. Waypoint transitions use position and yaw feedback from `vehicle_local_position` rather than fixed timers.

## Prerequisites

Project must be built as described in the root [README.md](../../README.md).

## Run

### Start the Micro XRCE-DDS Agent

```bash
# terminal 1
MicroXRCEAgent udp4 -p 8888
```

### Launch simulated drones (PX4 + Gazebo)

```bash
# terminal 2 — drone 0
cd PX4-Autopilot && make px4_sitl gz_x500

# terminal 3 — drone 1 (tested on PX4 v1.16.0-rc1)
mkdir -p /tmp/px4_instance1 && cd /tmp/px4_instance1
PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL=x500 PX4_GZ_MODEL_POSE="2,0,0,0,0,0" \
~/PX4-Autopilot/build/px4_sitl_default/bin/px4 \
~/PX4-Autopilot/build/px4_sitl_default/etc -i 1
```

### Run the app

```bash
# Be sure you sourced the workspace: source install/setup.bash
ros2 run two_trajects_2_sitl two_trajects_2_sitl
```
