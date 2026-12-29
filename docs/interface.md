# USV_nav 启动与接口

[构建与启动命令](../README.md)

## 港口仿真

仿真按职责拆分为三个独立终端入口，默认在终端 1 选择船型后，终端 2 与终端 3 自动读取 `/tmp/usv_sim_active_${ROS_DOMAIN_ID:-0}.json` 匹配当前船体（也可显式传 `boat:=catamaran|monohull`）：

- `sim.launch.py`：Gazebo 港口与船体、交通让行（`/{boat}/cmd_vel` -> `/{boat}/guarded_cmd_vel`）、PX4 SITL（GNSS + IMU + 磁罗盘 + 气压计，`/port_sitl/fmu`）、`px4_to_nav2`（`/{boat}/px4_odom`）与推进桥接。
- `perception.launch.py`：
  - `mode:=gnss`（默认标准方案）：转发 `/{boat}/px4_odom` 至 `/{boat}/odom`（`port_odom.py`），并桥接 `/{boat}/scan` 专供避障。
  - `mode:=lidar`（室内无 GNSS 调试备用方案）：启动 20 Hz `rf2o_laser_odometry`（延迟 1 s 连接激光桥以确保收到 `/tf_static`），默认经 `port_rf2o.py` 陀螺仪校正后输出至 `/{boat}/odom`（`gyro_aid:=false` 时直接输出原始 `rf2o`）。
- `control.launch.py`：
  - `mode:=nav`（默认）：`port_ready.py` 就绪检查后启动 Nav2。
  - `mode:=keyboard`：通过私有 FIFO 与原始终端转发交互式运行 `keyboard_to_px4`。

辅助节点 `port_rf2o.py` 按港口初始航向为零设计；若相邻 IMU 采样间隔超过 0.2 s 会停止发布，需重启感知终端。默认交通让行使用仿真位置，做纯激光避障测试时在终端 1 加 `traffic_guard:=false`。

## 模型与配置

`sim/models/` 存放船体与交通船，上游素材来源与许可统一记录在 [SOURCE.md](../sim/models/SOURCE.md)。双艇静水模型长 0.75 m，港口入口按比例生成 1.80 m 船体。港口几何由 `basin.py` 生成，基础世界、贴图和 Gazebo 布局位于 `sim/worlds/`。仿真包中的 `config/` 存放导航参数和行为树，`rviz2/` 存放显示配置。

## 键盘控制

`keyboard_to_px4` 以 `geometry_msgs/msg/Twist` 发布速度指令：仿真下通过 `-p boat:=catamaran|monohull` 自动映射至 `/{boat}/cmd_vel`（兼容 rf2o 与 PX4 SITL），实船下默认发布 `/cmd_vel` 并由 `cmd_vel_to_px4` 执行超时保护与模式安全检查。

## 实船

实船沿用 `usv_core` 的 `usv_comp.launch.py`、`usv_nav2.launch.py` 和 `usv_control.launch.py`。仿真专用的陀螺仪校正和自动解锁逻辑不进入实船启动流程。
