# USV_nav

Mapless autonomous navigation for an unmanned surface vehicle using ROS 2 Humble, PX4 and Nav2. The workspace supports indoor LiDAR odometry, outdoor PX4 GPS localization, and a shared Gazebo harbor for the catamaran and monohull.

<p align="center">
  <img width="46%" alt="USV autonomous navigation, overhead view" src="images/usv_nav_overhead.gif" />
  <img width="46%" alt="USV autonomous navigation, waterline view" src="images/usv_nav_waterline.gif" />
</p>

## Key Features

- One harbor for a catamaran and a monohull, with moving traffic and differential thrust.
- Nav2 waypoint navigation with standalone rf2o, indoor PX4 fusion or outdoor PX4 GNSS.
- Separate simulation and real-vessel launch files. The simulator uses its own PX4 namespace.

## System Requirements

| Component | Validated setup |
| --- | --- |
| Operating system | Ubuntu 22.04 |
| ROS and navigation | ROS 2 Humble, Nav2 1.1.20, RViz2 |
| Harbor simulation | Gazebo Harmonic (gz-sim 8), ros_gzharmonic_bridge |
| Indoor localization | rf2o_laser_odometry |
| Indoor / outdoor SITL | PX4 v1.16.2, Micro XRCE-DDS Agent 2.4.3, matching px4_msgs |

See the [release guide](docs/validation/harbor.md) for dependency revisions, the stock PX4 build and acceptance records.

## Quick Start Guide

### Build

Build `px4_msgs` and `rf2o_laser_odometry` in the shared ROS 2 workspace first. Build from the project workspace.

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/local_setup.bash
cd ~/USV_nav/ros2_ws
colcon build --packages-up-to usv_sim
source install/local_setup.bash
```

### Run

In a sourced terminal, run one simulation at a time. Gazebo and RViz open by default.
Use **Nav2 Goal** in RViz for one target or **Navigation 2** for waypoints.
Stop with Ctrl+C before switching vessels.

```bash
# Default harbor with the catamaran and standalone rf2o
ros2 launch usv_sim sim.launch.py

# Same harbor with the monohull
ros2 launch usv_sim sim.launch.py boat:=monohull
```

### PX4 SITL

Use a dedicated simulation terminal. Set the following variables only in that terminal.
The default PX4 checkout is `~/PX4-Autopilot`. Select either hull with `boat:=catamaran` or `boat:=monohull`.

```bash
export ROS_DOMAIN_ID=116
export GZ_PARTITION=usv_port_sitl

# Indoor LiDAR + gyro assistance + PX4 EKF2
ros2 launch usv_sim sim.launch.py boat:=monohull px4_sitl:=true indoor_mode:=true

# Outdoor GNSS + PX4 EKF2
ros2 launch usv_sim sim.launch.py boat:=catamaran px4_sitl:=true indoor_mode:=false
```

## Options

| Argument | Default | Effect |
| --- | --- | --- |
| `boat` | `catamaran` | Select the hull. Both use the same harbor. |
| `px4_sitl` | `false` | Start PX4 and the DDS agent with simulated propulsion. |
| `indoor_mode` | `auto` | Use rf2o without SITL or GNSS with SITL. Explicit `false` without SITL selects simulator odometry. |
| `gyro_aid` | `true` | Align rf2o increments with gyro yaw in indoor SITL. Set to `false` for the original input. |
| `traffic_guard` | `true` | Use simulated positions for traffic yielding. Disable for LiDAR-only avoidance. |
| `headless`, `rviz` | `false`, `true` | Set `headless:=true rviz:=false` for unattended tests. |
| `px4_dir`, `xrce_port` | `~/PX4-Autopilot`, `8896` | PX4 checkout and DDS agent port. |

The installed `port.launch.py` remains available for existing commands.
Use `ros2 launch usv_sim sim.launch.py --show-args` for all arguments.
See [interfaces and launch files](docs/interface.md) for the topic flow and test scenes.

## Real Vessel

Use fresh terminals without the simulation environment variables.

Run the sensor bridge, Nav2 and the control bridge in separate sourced terminals. Choose the bridge mode for the available localization sensors.

```bash
# Outdoor GPS (false) or indoor LiDAR odometry (true)
ros2 launch usv_core usv_comp.launch.py indoor_mode:=false

# Navigation
ros2 launch usv_core usv_nav2.launch.py

# Velocity bridge only. The operator controls arming and mode selection.
ros2 launch usv_core usv_control.launch.py

# Optional RViz
rviz2 -d "$(ros2 pkg prefix --share usv_core)/rviz2/usv_nav2_config.rviz"
```

The velocity bridge requires fresh armed Offboard status on `/fmu/out/vehicle_status_v1`. Use `status_topic:=/fmu/out/vehicle_status` for the unversioned interface. No automatic arming, mode change or disarming is issued by this hardware entry point. Verify the onboard failsafe and manual takeover independently. The default pivot bias is 0.15 m/s and is independent of the 0.30 m/s cruise minimum.

The onboard launch resolves both behavior trees from the installed package. Override `serial_device` and `serial_baud` as needed. The hardware bridge defaults to velocity commands. Only the harbor SITL launch selects reversible differential actuator control. Validate on hardware before deployment.

## Repository Layout

| Path | Contents |
| --- | --- |
| `ros2_ws/src/usv_core/` | PX4 bridges, localization interfaces, and real-vessel Nav2 configuration |
| `ros2_ws/src/usv_sim/` | Simulation launch files, propulsion and navigation integration |
| `sim/` | Gazebo models, worlds, textures and GUI layout |
| `tools/tests/` | Harbor, propulsion and bridge regression tests |
| `docs/` | Deployment, release and acceptance records |
| `images/` | Navigation demonstration GIFs |

Earlier indoor SITL tests before G10 included simulated pose in the external vision input.
The v0.3.0 figures predate gyro assistance. Compare runs using the same localization settings.

- [Harbor release guide and tests](docs/validation/harbor.md)
- [Calm-water models and dynamics checks](docs/validation/hydrodynamics.md)
- [USV development notes](docs/USV_开发文档.pdf)
