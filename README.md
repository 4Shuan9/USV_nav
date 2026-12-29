# USV_nav

Mapless autonomous navigation for an unmanned surface vehicle using ROS 2 Humble, PX4 and Nav2. The workspace supports indoor LiDAR odometry, outdoor PX4 GPS localization, and a shared Gazebo harbor for the catamaran and monohull.

<p align="center">
  <img width="46%" alt="USV autonomous navigation, overhead view" src="images/usv_nav_overhead.gif" />
  <img width="46%" alt="USV autonomous navigation, waterline view" src="images/usv_nav_waterline.gif" />
</p>

## System requirements

| Component | Validated setup |
| --- | --- |
| Operating system | Ubuntu 22.04 |
| ROS and navigation | ROS 2 Humble, Nav2 1.1.20, RViz2 |
| Harbor simulation | Gazebo Harmonic (gz-sim 8), ros_gzharmonic_bridge |
| Indoor localization | rf2o_laser_odometry |
| Indoor / outdoor SITL | PX4 v1.16.2, Micro XRCE-DDS Agent 2.4.3, matching px4_msgs |

See the [release guide](docs/USV_SIM_FREEZE.md) for dependency revisions, the stock PX4 build and acceptance records.

## Quick start

### Build

Build `px4_msgs` and `rf2o_laser_odometry` in the shared ROS 2 workspace first. From this repository's root, run:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/local_setup.bash
cd ros2_ws
colcon build --packages-up-to usv_sim
source install/local_setup.bash
```

### Harbor simulation

**G10 correction.** Earlier indoor PX4 results were contaminated by simulated pose data on the external vision channel. Use the [current acceptance records](docs/USV_SIM_FREEZE.md) for the isolated configuration. Navigation success is evaluated in the estimated frame and can coexist with substantial physical endpoint error.

Run one command at a time. Choose `catamaran` or `monohull` with `boat:=`. Gazebo and RViz open by default.

```bash
# Indoor mode with simulated LiDAR and rf2o odometry
ros2 launch usv_sim port.launch.py boat:=catamaran indoor_mode:=true

# Outdoor mode with PX4 GPS odometry and simulated thrusters
ROS_DOMAIN_ID=116 GZ_PARTITION=usv_port_sitl \
  ros2 launch usv_sim port.launch.py boat:=monohull px4_sitl:=true

# Indoor PX4 EKF2 with rf2o external position and velocity
ROS_DOMAIN_ID=116 GZ_PARTITION=usv_port_sitl \
  ros2 launch usv_sim port.launch.py boat:=monohull px4_sitl:=true indoor_mode:=true
```

For SITL, the launch expects a PX4 build under `~/PX4-Autopilot` by default. Pass `px4_dir:=/path/to/PX4-Autopilot` for a different installation. Use **Nav2 Goal** for a single target or the **Navigation 2** panel to send multiple waypoints.

### Real vessel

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

## Repository layout

| Path | Contents |
| --- | --- |
| `ros2_ws/src/usv_core/` | PX4 bridges, localization interfaces, and real-vessel Nav2 configuration |
| `ros2_ws/src/usv_sim/` | Simulation launch files, propulsion and navigation integration |
| `sim/` | Gazebo models, worlds and dynamics checks |
| `docs/` | Deployment, release and acceptance records |
| `images/` | Navigation demonstration GIFs |

- [Harbor release guide and tests](docs/USV_SIM_FREEZE.md)
- [Calm-water models and dynamics checks](sim/BPLUS.md)
- [USV development notes](docs/USV_开发文档.pdf)
