> Created with [Claude Code](https://claude.ai/code)

# takeoff_hold_land_2_sitl

ROS 2 node that controls two PX4 SITL drones concurrently via offboard control.

## What it does

Both drones run in parallel threads:

| Drone | Namespace | Takeoff | Hold | Land & Disarm |
|-------|-----------|---------|------|---------------|
| 0     | *(default)* | 5 m  | 5 s  | auto          |
| 1     | `px4_1`   | 10 m    | 10 s | auto          |

**Sequence per drone:** arm → offboard mode → climb to altitude → hold → land → disarm

## Prerequisites
It is assumed that project is built as described in the root README.md 

## Run

### Start the Micro XRCE-DDS Agent

```bash
# terminal 1
MicroXRCEAgent udp4 -p 8888
```

### Create simulating drones (PX4 + Gazebo)

```bash
# terminal 2 — drone 0
cd PX4-Autopilot && make px4_sitl gz_x500

# terminal 3 — drone 1
# command of how to launch the drone 1 may vary depend on PX4 version. Exactly this command was tested on PX4 v1.16.0-rc1-585-g0cddd3dfb0
mkdir -p /tmp/px4_instance1 && cd /tmp/px4_instance1
PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL=x500 PX4_GZ_MODEL_POSE="2,0,0,0,0,0" \
~/PX4-Autopilot/build/px4_sitl_default/bin/px4 \
~/PX4-Autopilot/build/px4_sitl_default/etc -i 1
```

## Run the app finally

```bash
# Be sure you sourced the workspace `source install/setup.bash`
ros2 run takeoff_hold_land_2_sitl takeoff_hold_land_2_sitl
```
