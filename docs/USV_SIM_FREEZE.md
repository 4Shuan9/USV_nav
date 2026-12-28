# USV_nav 仿真发布版 v0.1.1

## 验证环境

Ubuntu 22.04，ROS 2 Humble，Gazebo Harmonic（gz-sim 8.16.0），
ros_gzharmonic_bridge 0.244.12，Nav2 1.1.20，RViz 11.2.30，
Micro XRCE-DDS Agent 2.4.3。需要对应的 Gazebo 开发包及 Python
Transport 13 / Messages 10 绑定。

ROS 2 依赖工作区包含以下版本。

- `px4_msgs` `392e831c1f659429ca83902e66820d7094591410`

- `rf2o_laser_odometry` `b38c68e46387b98845ecbfeb6660292f967a00d3`

PX4 SITL 使用 v1.16.2（`54f0455ffcd755534539a7cf33a09a20bf71d29d`）。
验收机器上的 PX4 源码差异保存在 [g8_px4_sitl.patch](g8_px4_sitl.patch)。
从原版复现该环境时，在独立 PX4 checkout 中应用补丁并构建 `px4_sitl_default`。
`px4_dir` 指向包含 `build/px4_sitl_default/bin/px4` 的 PX4 根目录。
本项目的港口场景与船体位于本归档中。

## 从归档构建

先构建上述 ROS 2 依赖。解包后，在归档根目录执行以下命令。

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/local_setup.bash
cd ros2_ws
colcon build --packages-up-to usv_sim
source install/local_setup.bash
```

## 启动港口

```bash
# 室内定位
ros2 launch usv_sim port.launch.py boat:=catamaran indoor_mode:=true
ros2 launch usv_sim port.launch.py boat:=monohull indoor_mode:=true

# 室外定位与 PX4 推进闭环
ROS_DOMAIN_ID=116 GZ_PARTITION=usv_port_sitl ros2 launch usv_sim port.launch.py boat:=catamaran px4_sitl:=true
ROS_DOMAIN_ID=116 GZ_PARTITION=usv_port_sitl ros2 launch usv_sim port.launch.py boat:=monohull px4_sitl:=true
```

每次运行一艘艇。切换前结束当前 launch，释放 PX4 实例和 DDS 端口。
默认打开 Gazebo 和 RViz，在 RViz 的 Navigation 2 面板选航点。
`rviz:=false` 可关闭 RViz，`xrce_port` 默认 8896。
`indoor_mode:=false` 且未启用 SITL 时使用 Gazebo 里程计。

## 验收记录

统一航线在 odom 坐标系下依次为 (1.8, 0, 0)、(3.3, 0, 0)、
(5.2, 0.45, 0.25)，单位为米、米、弧度。

| 模式 | 双体船 | 单体船 |
|---|---|---|
| rf2o | 3/3 航点 | 3/3 航点 |
| PX4 SITL | 3/3 航点，取消后两桨归零 | 修复末段前移后连续 3 轮均通过 3/3 航点 |

[验收原始结果及修复前后时序](g8_evidence/) 随源码归档保存。
水动力采用仿真参数。港口主动让行使用 Gazebo 交通船位置。SITL 对物理
电调解锁回报检查有专用设置。木质栈桥使用内置几何，本地 Sketchfab
导出件沿用版本控制排除规则。模型来源见各模型目录。

## 解包复核

在独立目录重新构建 `usv_core` 和 `usv_sim`。双体船 rf2o 与单体船
PX4 SITL 均达到 Nav2 激活，PX4 SITL 完成解锁。启动复核使用 Gazebo 服务端。

## 关停复核

v0.1.1 将 Offboard 桥接的关停流程移到执行器退出之后，由主线程在 ROS
上下文仍有效时发送切换模式与解除解锁指令。双体船通过关闭 Gazebo 触发
关停，桥接进程正常退出。单体船接收 SIGTERM 后也正常退出，PX4 日志确认
解除解锁。两轮均使用已解锁的 PX4 SITL。见 [关停记录](g8_evidence/shutdown_sitl.txt)。
