# USV_nav

Mapless autonomous navigation for an unmanned surface vehicle built with ROS 2 Humble, PX4, and Nav2.

<p align="center">
  <img width="46%" alt="USV autonomous navigation, overhead view" src="images/usv_nav_overhead.gif" />
  <img width="46%" alt="USV autonomous navigation, waterline view" src="images/usv_nav_waterline.gif" />
</p>

## Key Features

- Shared Gazebo harbor with PX4 SITL (GNSS + IMU + compass) for catamaran and monohull vessels.
- Three decoupled terminals: simulation (hull), perception (GNSS default / LiDAR backup), and control (Nav2 default / keyboard).
- Isolated real-vessel entry points with optional indoor `rf2o` fallback.

## Requirements

| Component | Version |
| --- | --- |
| OS | Ubuntu 22.04 |
| ROS & Nav2 | ROS 2 Humble, Nav2 1.1.20, RViz2 |
| Simulator | Gazebo Harmonic (gz-sim 8), `ros_gzharmonic_bridge` |
| Indoor Odometry | `rf2o_laser_odometry` |
| Autopilot & DDS | PX4 v1.16.2, Micro XRCE-DDS Agent 2.4.3, matching `px4_msgs` |

## Build

For a fresh PX4 v1.16.2 checkout, apply the magnetometer interface patch once and rebuild `px4_sitl_default`:

```bash
git -C ~/PX4-Autopilot apply ~/USV_nav/sim/px4_magnetometer.patch
make -C ~/PX4-Autopilot px4_sitl_default
```

Build `px4_msgs` and `rf2o_laser_odometry` in `~/ros2_ws` first, then build this workspace:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/local_setup.bash
cd ~/USV_nav/ros2_ws
colcon build --packages-up-to usv_sim
source install/local_setup.bash
```

## Simulation

Run one vessel at a time across three terminals (`px4_dir` defaults to `~/PX4-Autopilot`). Terminals 2 and 3 automatically detect the active hull from Terminal 1. Set the same `ROS_DOMAIN_ID` and `GZ_PARTITION` in all terminals if running alongside other ROS/Gazebo stacks.

```bash
# Terminal 1 — Simulation & PX4 SITL (default: catamaran; switch with boat:=monohull)
ros2 launch usv_sim sim.launch.py

# Terminal 2 — Perception & RViz (default: GNSS + LiDAR obstacle avoidance; indoor backup: mode:=lidar)
ros2 launch usv_sim perception.launch.py

# Terminal 3 — Control (default: Nav2; manual teleop: mode:=keyboard)
ros2 launch usv_sim control.launch.py
```

Send targets via **Nav2 Goal** or the **Navigation 2** panel in RViz.

### Options

| Argument | Launch File | Default | Description |
| --- | --- | --- | --- |
| `boat` | `sim` | `catamaran` | `catamaran` or `monohull` (auto-detected by `perception` / `control`) |
| `mode` | `perception` | `gnss` | `gnss` (standard PX4 EKF2) or `lidar` (indoor `rf2o` backup) |
| `gyro_aid` | `perception` | `true` | Align `rf2o` increments with gyro yaw when `mode:=lidar` |
| `rviz` | `perception` | `true` | Launch RViz2 |
| `mode` | `control` | `nav` | `nav` (autonomous Nav2) or `keyboard` (interactive teleop) |
| `traffic_guard` | `sim` | `true` | Yield to moving harbor traffic (`false` for LiDAR-only avoidance) |
| `headless` | `sim` | `false` | Run Gazebo server without GUI |
| `px4_dir`, `xrce_port` | `sim` | `~/PX4-Autopilot`, `8896` | PX4 root directory and DDS UDP port |

Run `ros2 launch usv_sim <file> --show-args` for all arguments.

## Real Vessel

Open fresh terminals without simulation environment variables (`ROS_DOMAIN_ID`, `GZ_PARTITION`):

```bash
ros2 launch usv_core usv_comp.launch.py indoor_mode:=false   # sensor & DDS bridge (true for indoor rf2o)
ros2 launch usv_core usv_nav2.launch.py                      # Nav2 stack
ros2 launch usv_core usv_control.launch.py                   # velocity bridge
rviz2 -d "$(ros2 pkg prefix --share usv_core)/rviz2/usv_nav2_config.rviz"  # optional
```

- Arming, Offboard mode, and disarming stay with the operator (`usv_control.launch.py` never auto-arms or disarms).
- Defaults: `status_topic:=/fmu/out/vehicle_status_v1` (use `/fmu/out/vehicle_status` if unversioned), `serial_device:=/dev/ttyS7`, `serial_baud:=1500000`.
- Uses velocity commands on hardware (`turn_surge_bias:=0.15` m/s); direct reversible actuator mode is SITL-only.

## Keyboard Teleop

In simulation, launch Terminal 3 with `ros2 launch usv_sim control.launch.py mode:=keyboard`. On the real vessel (while armed in Offboard, without concurrent Nav2 goals), run:

```bash
ros2 run usv_core keyboard_to_px4
```

Keys: `W`/`S` or `Up`/`Down` forward/reverse · `A`/`Q`/`Left` turn left · `D`/`E`/`Right` turn right · `Space`/`X` stop · `Esc`/`Ctrl+C` stop & exit. Override limits with `cmd_vel_topic`, `max_linear_vel`, `max_reverse_vel`, and `max_angular_vel`.

## Repository Layout

| Path | Contents |
| --- | --- |
| `ros2_ws/src/usv_core/` | PX4 bridges, localization, keyboard teleop, and real-vessel Nav2 config |
| `ros2_ws/src/usv_sim/` | Harbor launch, Gazebo plugins, propulsion, and simulation Nav2 config |
| `sim/` | Vessel/traffic models, world templates, textures, and GUI layout |
| `docs/` | Interface notes and development documentation |
| `images/` | Navigation demo GIFs |

See [docs/interface.md](docs/interface.md) · [sim/models/SOURCE.md](sim/models/SOURCE.md) · [docs/USV_开发文档.pdf](docs/USV_开发文档.pdf) · [LICENSE](LICENSE)
