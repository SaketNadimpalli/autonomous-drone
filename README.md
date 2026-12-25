# Autonomous Drone

An indoor drone that maps and explores a house by itself. It is built in simulation
first, in 2D at a fixed height and then in full 3D, before moving to real hardware.

The mapping, planning and exploration algorithms are written from scratch.

**Status:** takeoff, landing and velocity control work in simulation.

## Requirements

- Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic
- PX4 v1.17.0 in `~/PX4-Autopilot`
- Micro XRCE-DDS Agent v2.4.3
- [px4_msgs](https://github.com/PX4/px4_msgs) on `release/1.17`

## Layout

This repo sits in the `src` folder of a ROS 2 workspace, next to `px4_msgs`:

```
~/drone_ws/src/
├── px4_msgs/            PX4 message definitions (separate repo)
└── autonomous-drone/    this repo, one ROS package per job
    └── px4_adapter/     the only package that knows about PX4
```

## Build

```bash
mkdir -p ~/drone_ws/src && cd ~/drone_ws/src
git clone -b release/1.17 https://github.com/PX4/px4_msgs.git
git clone https://github.com/SaketNadimpalli/autonomous-drone.git
cd ~/drone_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

## Run

Use one terminal for each. In the ROS terminals, first run
`source ~/drone_ws/install/setup.bash`.

```bash
cd ~/PX4-Autopilot && make px4_sitl gz_x500       # 1. simulator
MicroXRCEAgent udp4 -p 8888                       # 2. PX4 <-> ROS bridge
ros2 run px4_adapter adapter                      # 3. adapter
ros2 run teleop_twist_keyboard teleop_twist_keyboard   # 4. keyboard control
```

Then take off and land from another terminal:

```bash
ros2 service call /takeoff std_srvs/srv/Trigger
ros2 service call /land std_srvs/srv/Trigger
```

With no ground station connected, PX4 refuses to arm. **In simulation only**, turn that
check off by typing this in the PX4 terminal:

```
param set NAV_DLL_ACT 0
```

Never carry this setting over to a real drone.

## px4_adapter

Turns simple ROS commands into PX4 offboard control.

| Name | Type | Purpose |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Body-frame velocity: x forward, y left, z up |
| `/takeoff` | `std_srvs/Trigger` | Arm and climb to `takeoff_height` |
| `/land` | `std_srvs/Trigger` | Land at the current position |

| Parameter | Default | Meaning |
|---|---|---|
| `takeoff_height` | 1.5 m | Height to climb to |
| `min_height`, `max_height` | 0.5 m, 5.0 m | Height limits while flying |
| `max_speed`, `max_climb` | 1.0 m/s, 0.5 m/s | Speed limits |
| `max_yaw_rate` | 1.0 rad/s | Turn rate limit |
| `cmd_timeout` | 1.0 s | Hover if no command arrives for this long |

If a takeoff fails, the adapter logs why PX4 refused to arm.

## Branches

`main` always works. Each piece is built on its own `feature/...` branch and merged once
it has been tested in simulation.
