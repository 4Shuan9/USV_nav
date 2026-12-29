# USV_nav

Mapless autonomous navigation for an unmanned surface vehicle built with ROS 2 Humble, PX4, Gazebo, and Nav2.

<p align="center">
  <img width="46%" alt="USV autonomous navigation, overhead view" src="images/usv_nav_overhead.gif" />
  <img width="46%" alt="USV autonomous navigation, waterline view" src="images/usv_nav_waterline.gif" />
</p>

## Key Features

* **Shared Gazebo Harbor:** PX4 SITL simulation with GNSS, IMU, compass, and moving harbor traffic for both catamaran and monohull vessels.
* **Three Decoupled Terminals:** Separate launch files for simulation (hull selection), perception (GNSS default / LiDAR backup), and control (Nav2 default / keyboard teleop).
* **GNSS Standard & Indoor Backup:** Uses PX4 EKF2 localization with LiDAR obstacle avoidance by default, while keeping `rf2o_laser_odometry` as an indoor/GNSS-denied fallback.
* **Isolated Real-Vessel Entry Points:** Dedicated `usv_core` launch files keep hardware runs free of simulation environment variables and leave arming/Offboard control with the operator.

## System Requirements

| Component | Version |
| :--- | :--- |
| Ubuntu | 22.04 |
| ROS 2 | Humble |
| Nav2 | 1.1.20 |
| PX4 Autopilot | 1.16.2 |
| px4_msgs | release/1.16 |
| Micro-XRCE-DDS-Agent | 2.4.3 |
| Gazebo | Harmonic |
| ros_gz_bridge | gzharmonic |
| rf2o_laser_odometry | Humble (optional, indoor backup) |

## Quick Start Guide

### Build

For a new PX4 checkout, apply the magnetometer interface patch once and rebuild PX4:

```bash
git -C ~/PX4-Autopilot apply ~/USV_nav/sim/px4_magnetometer.patch
cd ~/PX4-Autopilot
make px4_sitl_default -j2
```

Build the ROS packages:

```bash
cd ~/USV_nav/ros2_ws
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install
source install/setup.bash
```

`~/ros2_ws` is the dependency workspace containing `px4_msgs` (and optional `rf2o_laser_odometry`).
Adjust it to your installation. Load the following environment in each new terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/USV_nav/ros2_ws/install/setup.bash
```

### Run

Run one vessel at a time across three separate terminals (set the same `ROS_DOMAIN_ID` and `GZ_PARTITION` in all terminals if running alongside other ROS/Gazebo stacks):

```bash
# 1. Simulation, PX4 SITL and DDS agent (default: catamaran; switch with boat:=monohull)
ros2 launch usv_sim sim.launch.py

# 2. Perception and RViz (default: GNSS + LiDAR obstacle avoidance; indoor backup: mode:=lidar)
ros2 launch usv_sim perception.launch.py

# 3. Control (default: Nav2; manual teleop: mode:=keyboard)
ros2 launch usv_sim control.launch.py
```

Terminals 2 and 3 automatically detect the active hull from Terminal 1. Send targets via **Nav2 Goal** or the **Navigation 2** panel in RViz.

## Options

| Selection | Command option |
|:---:|---|
| Vessel hull | Simulation: `boat:=catamaran` (default) or `boat:=monohull` |
| Perception mode | Perception: `mode:=gnss` (default) or `mode:=lidar` (indoor `rf2o` backup) |
| Gyro-aided `rf2o` | Perception: `gyro_aid:=true` (default) or `gyro_aid:=false` |
| RViz window | Perception: `rviz:=true` (default) or `rviz:=false` |
| Control mode | Control: `mode:=nav` (default) or `mode:=keyboard` (interactive teleop) |
| Harbor traffic guard | Simulation: `traffic_guard:=true` (default) or `traffic_guard:=false` |
| Headless simulation | Simulation: `headless:=true` |
| PX4 / DDS overrides | Simulation: `px4_dir:=~/PX4-Autopilot`, `xrce_port:=8896` |

## Real Vessel

Open fresh terminals without simulation environment variables (`ROS_DOMAIN_ID`, `GZ_PARTITION`):

```bash
# 1. Sensor and DDS bridge (default: outdoor GPS; indoor rf2o backup: indoor_mode:=true)
ros2 launch usv_core usv_comp.launch.py indoor_mode:=false

# 2. Nav2 stack
ros2 launch usv_core usv_nav2.launch.py

# 3. Velocity bridge (never auto-arms or disarms)
ros2 launch usv_core usv_control.launch.py

# Optional: RViz2
rviz2 -d "$(ros2 pkg prefix --share usv_core)/rviz2/usv_nav2_config.rviz"
```

Defaults: `status_topic:=/fmu/out/vehicle_status_v1` (use `/fmu/out/vehicle_status` if unversioned), `serial_device:=/dev/ttyS7`, `serial_baud:=1500000`, `turn_surge_bias:=0.15` m/s.

For manual keyboard teleop on the real vessel (armed in Offboard, without concurrent Nav2 goals):

```bash
ros2 run usv_core keyboard_to_px4
```

Keys: `W`/`S` or `Up`/`Down` forward/reverse · `A`/`Q`/`Left` turn left · `D`/`E`/`Right` turn right · `Space`/`X` stop · `Esc`/`Ctrl+C` stop & exit.

---

See [docs/interface.md](docs/interface.md) · [sim/models/SOURCE.md](sim/models/SOURCE.md) · [docs/USV_开发文档.pdf](docs/USV_开发文档.pdf) · [LICENSE](LICENSE)
