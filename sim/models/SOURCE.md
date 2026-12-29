# 模型、贴图与项目来源

本文件集中记录 `USV_nav` 仿真模型、贴图及相关基础项目来源。仓库源代码采用根目录 [LICENSE](../../LICENSE)（Apache-2.0）；第三方模型与贴图各自遵循其原始许可。

## 场景与船体模型

| 素材 | 来源与许可 | 工程内文件 |
| --- | --- | --- |
| `blueboat_750`（共享网格） | BlueRobotics BlueBoat CAD 与 [ArduPilot/SITL_Models](https://github.com/ArduPilot/SITL_Models/tree/28de13e4011096a403f3cf3e0119e5062a1305d5/Gazebo/models/blueboat)（作者 Rhys Mainwaring）；仅保留双体与单体船复用的 10 个 `.dae` 外观与螺旋桨网格 | `blueboat_750/meshes/`、`blueboat_750/model.config` |
| `catamaran_750` | 本工程 0.75 m 双体测量艇模型（港口入口按 Froude 相似律缩放至 1.80 m），复用 `blueboat_750` 船体/螺旋桨网格并添加调查舱体与估计水动力参数 | `catamaran_750/` |
| `monohull_750` | 本工程 0.75 m 单体艇模型（港口入口缩放至 1.80 m）；船壳轮廓改自 [IAcquaBotSim](https://github.com/BraJavSa/IAcquaBotSim)（`usv_description/models/WAM-V-Base/mesh/balsa.dae`），螺旋桨复用 `blueboat_750` | `monohull_750/` |
| `port_watercraft` | [Kenney Watercraft Kit 2.1](https://www.kenney.nl)，CC0 1.0；港口货船、集装箱、拖船、巡逻快艇与摆渡客船网格 | `port_watercraft/`（含 `License.txt`） |
| 港口岸线与栈桥 | 由 `ros2_ws/src/usv_sim/scripts/basin.py` 按几何原语程序化生成 | 运行时生成临时 `.obj`/`.mtl` |
| 水面贴图 | 本工程港口水面 albedo 与程序生成法线贴图 | `sim/worlds/textures/harbor_water.png`、`harbor_water_normal.png` |
| `forest_rock_01`、`forest_rock_03` | 源自 `UAV_lumberjack`（Forest Nature Set）的纯视觉水底灰石模型（无碰撞体，仅用于渲染） | `forest_rock_01/`、`forest_rock_03/` |

> 各模型质量、惯量、附加质量与水动力阻尼均为用于导航联调的仿真估计值，未经过实船辨识。

## 基础与依赖项目

1. [PX4-Autopilot](https://github.com/PX4/PX4-Autopilot) — PX4 飞控与 SITL。
2. [px4_msgs](https://github.com/PX4/px4_msgs) — PX4 ROS 2 消息定义。
3. [Micro-XRCE-DDS-Agent](https://github.com/eProsima/Micro-XRCE-DDS-Agent) — PX4 与 ROS 2 / DDS 通信代理。
4. [gz-sim](https://github.com/gazebosim/gz-sim) — Gazebo Sim（Harmonic / gz-sim 8）仿真器。
5. [Nav2](https://github.com/ros-navigation/navigation2) — 自主导航框架。
6. [rf2o_laser_odometry](https://github.com/MAPIRlab/rf2o_laser_odometry) — 室内平面激光里程计。
