# USV_nav

A ROS 2 Humble + PX4 + Nav2 mapless autonomous navigation workspace for an unmanned surface vehicle (USV), supporting both outdoor GPS and indoor 2D LiDAR (`rf2o`) odometry modes.

<p align="center">
  <img width="46%" alt="USV autonomous navigation (overhead view)" src="images/usv_nav_overhead.gif" />
  <img width="46%" alt="USV autonomous navigation (waterline view)" src="images/usv_nav_waterline.gif" />
</p>

## Key Features

* **Dual-Mode Localization:** Switch between outdoor GPS (default) and indoor 2D LiDAR odometry via `usv_comp.launch.py indoor_mode:=false|true`.
* **PX4 Bidirectional Bridge:** C++ nodes synchronizing odometry and velocity commands between PX4 and Nav2 (`px4_to_nav2`, `rf2o_to_px4`, `cmd_vel_to_px4`, `keyboard_to_px4`, `usv_offboard_test`).
* **Mapless Nav2 Stack:** Configured with `RegulatedPurePursuitController` and a custom spin-free behavior tree (`usv_mapless_bt.xml`) tailored for USV dynamics.
* **LiDAR Watchdog:** `lidar_watchdog.py` monitors `/scan` health and automatically restarts the `m1ct_d2` LiDAR node if it stalls.
* **System Documentation:** Architecture and deployment notes are archived in [`docs/USV_开发文档.pdf`](docs/USV_开发文档.pdf).

## System Requirements

| Component | Requirement |
| :--- | :--- |
| Ubuntu | 22.04 |
| ROS 2 | Humble |
| Navigation | Nav2 (`nav2_bringup`) |
| PX4 Interface | `px4_msgs` (in `~/ros2_ws`) |
| DDS Middleware | `Micro-XRCE-DDS-Agent` |
| LiDAR Odometry | `rf2o_laser_odometry` (`ros2` branch, in `~/ros2_ws`) |

## Quick Start Guide

### Build

`~/ros2_ws` is the shared dependency workspace containing `px4_msgs` and `rf2o_laser_odometry`. Clone and build `rf2o_laser_odometry` there first:

```bash
# Clone and build rf2o_laser_odometry in the shared dependency workspace ~/ros2_ws
cd ~/ros2_ws/src
git clone -b ros2 https://github.com/MAPIRlab/rf2o_laser_odometry.git
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select rf2o_laser_odometry
```

Then build the `USV_nav` workspace:

```bash
cd ~/USV_nav/ros2_ws
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install
source install/setup.bash
```

### Run

Load the environment in each new terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/USV_nav/ros2_ws/install/setup.bash
```

```bash
# 1a. Hardware bridge — Outdoor GPS mode (default)
ros2 launch usv_core usv_comp.launch.py indoor_mode:=false

# 1b. Hardware bridge — Indoor 2D LiDAR (rf2o) mode
ros2 launch usv_core usv_comp.launch.py indoor_mode:=true

# 2. Mapless Nav2 stack
ros2 launch usv_core usv_nav2.launch.py

# 3. RViz2 visualization (optional)
rviz2 -d ~/USV_nav/ros2_ws/src/usv_core/rviz2/usv_nav2_config.rviz
```

> **Note:** `ros2_ws/src/usv_core/config/usv_nav2_params.yaml` keeps the onboard OrangePi BT XML path (`/home/orangepi/usv_ws/install/usv_core/share/usv_core/config/usv_mapless_bt.xml`) for real-boat deployment. Update it to match your local install path if running Nav2 on another host.

## Harbor simulation

See the [frozen simulation build, launch commands and acceptance record](docs/USV_SIM_FREEZE.md).
