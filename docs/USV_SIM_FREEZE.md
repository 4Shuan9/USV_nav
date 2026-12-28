# USV_nav 仿真发布版 v0.2.0

## 验证环境

Ubuntu 22.04，ROS 2 Humble，Gazebo Harmonic（gz-sim 8.16.0），
ros_gzharmonic_bridge 0.244.12，Nav2 1.1.20，RViz 11.2.30，
Micro XRCE-DDS Agent 2.4.3。需要对应的 Gazebo 开发包及 Python
Transport 13 / Messages 10 绑定。

ROS 2 依赖工作区包含以下版本。

- `px4_msgs` `392e831c1f659429ca83902e66820d7094591410`

- `rf2o_laser_odometry` `b38c68e46387b98845ecbfeb6660292f967a00d3`

PX4 SITL 使用 v1.16.2（`54f0455ffcd755534539a7cf33a09a20bf71d29d`）。
本版用原版源码构建 `make px4_sitl_default`，无需 G8 补丁。旧补丁仅用于追溯 `usv-sim-v0.1.1`，不要应用到本版。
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

## G9 运行选项

- 不传 `indoor_mode` 时，普通启动走 rf2o，启用 PX4 SITL 后走 GNSS。室内融合示例为 `ros2 launch usv_sim port.launch.py boat:=monohull px4_sitl:=true indoor_mode:=true`，两种船型均可用。
- 室内融合使用 20 Hz 激光里程计向 PX4 提供外部水平位置和速度，磁航向、气压高度。仿真仍有 GNSS 传感器，EKF2 禁用 GNSS 位置及速度融合。普通 rf2o 模式为 10 Hz。
- SITL 使用 25 Hz Offboard 可逆双桨直接控制，按模型读取阻尼、惯量、推力和桨间距。适配器仅转发有效成对输出。实船默认保留 10 Hz 速度接口，`differential_drive=false`。指令超时默认 0.5 s。仿真专用的解锁、推进及估计器配置仅在 SITL 进程生效。
- `traffic_guard:=true` 默认按本艇与交通船的 Gazebo 真值预测交会。设为 `false` 时关闭辅助让行，Nav2 仍用激光避障。可加 `lidar_noise:=0.015 rear_blind_deg:=20`，分别表示测距高斯噪声标准差（米）和后方盲区总角度（度），默认均为零。
- `headless:=true rviz:=false` 关闭图形界面。慢机可增大 `rf2o_delay`、`nav2_delay`、`offboard_delay`，默认分别为 2、4、8 s。实船串口参数为 `serial_device` 和 `serial_baud`，默认 /dev/ttyS7、1500000。启动前自行确认串口空闲。

## G9 验收记录

统一航线在 odom 坐标系下依次为 (1.8, 0, 0)、(3.3, 0, 0)、
(5.2, 0.45, 0.25)，单位为米、米、弧度。

主测试依次发送三个航点，完成后发起返航，在两桨均已出力时取消。抵达和取消后均要求 6 s 内收到双桨指令及响应共四路新鲜数据，绝对值均低于 0.1 N。表中距离为任务成功时 Gazebo 真值到末航点的平面距离，单次记录，不代表定位精度上限。

| 模式 | 船型 | 航点 | 取消停桨 | 真值距终点 (m) |
|---|---|---|---|---:|
| rf2o | 双体船 | 3/3 | 通过 | 0.333 |
| rf2o | 单体船 | 3/3 | 通过 | 0.413 |
| PX4 GNSS | 双体船 | 3/3 | 通过 | 0.242 |
| PX4 GNSS | 单体船 | 3/3 | 通过 | 0.165 |
| PX4 室内融合 | 双体船 | 3/3 | 通过 | 0.267 |
| PX4 室内融合 | 单体船 | 3/3 | 通过 | 0.263 |
| 连续导航补测 | 双体船 | 3/3 | 通过 | 0.152 |
| 连续导航补测 | 单体船 | 3/3 | 通过 | 0.262 |

连续导航补测使用 NavigateThroughPoses，关闭辅助让行，加入 0.015 m 测距噪声和 20° 后方盲区。连续模式只判定整条路径完成，途经点不要求停船。[港口记录](g9_evidence/harbor.json) 的 seconds 为任务墙钟秒数，odom 与 truth 为成功时的平面坐标。纯 rf2o 存在累计漂移。航线通过不能替代实船定位与水动力标定。

从已加载工作区的仓库根目录执行，SITL 测试需独占 PX4 与 UDP 8896。默认自动清理测试目录，可用 `--out /tmp/test_usv_result.json` 保存结果及同名日志。

```bash
set -e
for boat in catamaran monohull; do
  for mode in rf2o sitl indoor; do
    python3 sim/tests/test_port_acceptance.py --boat "$boat" --mode "$mode"
  done
  python3 sim/tests/test_port_acceptance.py --boat "$boat" --mode rf2o --through --no-guard --noise 0.015 --blind 20
done
(cd sim && python3 tests/test_bplus.py)
```

[静水试验](../sim/BPLUS.md) 使用 750 mm 模型，港口使用 1.80 m 模型。港口栈桥使用内置几何，旧木栈桥素材不安装。历史 [G8 记录](g8_evidence/) 对应旧版本。

## 解包与关停复核

独立解包构建两个 ROS 包，使用原版 PX4 复测双体船室外 GNSS、单体船室内融合，并复测双体船 rf2o。工作区补测单体船连续导航。见[复核数据](g9_evidence/recheck.json)。

初次测试发现 rf2o 偶尔在静态变换送达前读取首帧，现于 rf2o 进程启动 1 s 后接通扫描桥。验收脚本检查首次变换失败、异常退出及强制终止。纯 rf2o 测试请求 Gazebo 服务端关停，SITL 测试向 launch 发送 SIGINT，允许 MicroXRCEAgent 随该信号退出。实船 Nav2 只用隔离的静态坐标变换验证激活，未连接硬件。
