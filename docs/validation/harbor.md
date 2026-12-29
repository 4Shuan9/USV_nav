# USV_nav 港口仿真 v0.4.0

本版统一使用 `sim.launch.py`，兼容 `port.launch.py`。室内 SITL 默认启用陀螺仪辅助，独立 rf2o 和实船接口保持不变。详见[启动与接口](../interface.md)。下方 G10 记录属于 v0.3.0。

## 验证环境

Ubuntu 22.04，ROS 2 Humble，Gazebo Harmonic（gz-sim 8.16.0），
ros_gzharmonic_bridge 0.244.12，Nav2 1.1.20，RViz 11.2.30，
Micro XRCE-DDS Agent 2.4.3。需要对应的 Gazebo 开发包及 Python
Transport 13 / Messages 10 绑定。

ROS 2 依赖工作区包含以下版本。

- `px4_msgs` `392e831c1f659429ca83902e66820d7094591410`

- `rf2o_laser_odometry` `b38c68e46387b98845ecbfeb6660292f967a00d3`

PX4 SITL 使用 v1.16.2（`54f0455ffcd755534539a7cf33a09a20bf71d29d`）。
可用 `make px4_sitl_default` 构建。本次复测使用本机已有 SITL 二进制，工作区含磁力计兼容和 DDS 轮询修改，未设置 PX4_GZ_MAGNETOMETER，未修改 PX4 源码。旧补丁仅用于追溯 `usv-sim-v0.1.1`，不要应用到本版。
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

## 运行选项

- 不传 `indoor_mode` 时，普通启动走 rf2o，启用 PX4 SITL 后走 GNSS。室内融合示例为 `ros2 launch usv_sim port.launch.py boat:=monohull px4_sitl:=true indoor_mode:=true`，两种船型均可用。
- 室内融合使用 20 Hz 激光里程计向 PX4 提供外部水平位置和速度，磁航向、气压高度。仿真仍有 GNSS 传感器，EKF2 禁用 GNSS 位置及速度融合。普通 rf2o 模式为 10 Hz。
- SITL 使用 25 Hz Offboard 可逆双桨直接控制，按模型读取阻尼、惯量、推力和桨间距。适配器仅转发有效成对输出。实船默认保留 10 Hz 速度接口，`differential_drive=false`。指令超时默认 0.5 s。仿真专用的解锁、推进及估计器配置仅在 SITL 进程生效。
- `traffic_guard:=true` 默认按本艇与交通船的 Gazebo 真值预测交会。设为 `false` 时关闭辅助让行，Nav2 仍用激光避障。可加 `lidar_noise:=0.015 rear_blind_deg:=20`，分别表示测距高斯噪声标准差（米）和后方盲区总角度（度），默认均为零。
- `headless:=true rviz:=false` 关闭图形界面。慢机可增大 `rf2o_delay`、`nav2_delay`、`offboard_delay`，默认分别为 2、4、8 s。实船串口参数为 `serial_device` 和 `serial_baud`，默认 /dev/ttyS7、1500000。启动前自行确认串口空闲。


## G10 验收与 G9 更正

Gazebo 的 OdometryPublisher 默认向 /model/{boat}/odometry_with_covariance 发布仿真里程计。PX4 GZBridge 订阅它并发布 vehicle_visual_odometry，与 rf2o 外部输入并存。G9 的室内融合结果受此影响，不能作为 rf2o 精度证据。旧记录仅供追溯。本版把该发布端移到 /{boat}/truth_covariance，同时监测旧通道。真值仍用于评估和可选的交通让行。

启动 Nav2 前等待新鲜的雷达、里程计和坐标变换，最长等待 60 s。启动延时是最早检查时间。SITL 的解锁请求只由仿真适配器在状态、定位有效且进入 Offboard 后发出。交会预测采用指令速度和同向滑行速度中较大者，去掉 0.55 m/s 下限。离线覆盖交会、远离、转向、数据过期、低速与滑行共 12 项逻辑检查。

主航线在 odom 坐标系下为 (1.8, 0, 0)、(3.3, 0, 0)、(5.2, 0.45, 0.25)，单位为米、米、弧度。每组一次。Nav2 到达后发起返航，双桨出力后取消。到达和取消均要求 8 s 内观测到两桨指令和响应的绝对值连续 1 s 小于 0.1 N，按墙钟采样检查。滑行列为取消确认至停桨检查结束的净位移。末点偏差为任务成功时真值距目标的距离，定位偏差为当时最新里程计与真值的距离，未做时间插值。两者均不作为 Nav2 动作成功判据。

| 模式 | 船型 | 任务与停桨 | 末点偏差 (m) | 定位偏差 (m) | 取消后滑行 (m) |
|---|---|---|---:|---:|---:|
| rf2o | 单体船 | 通过 | 0.426 | 0.550 | 0.0069 |
| rf2o | 双体船 | 通过 | 0.351 | 0.491 | 0.0007 |
| GNSS SITL | 单体船 | 通过 | 0.293 | 0.053 | 0.0469 |
| GNSS SITL | 双体船 | 通过 | 0.330 | 0.077 | 0.0412 |
| 室内 SITL | 单体船 | 通过 | 0.703 | 0.924 | 0.0086 |
| 室内 SITL | 双体船 | 通过 | 0.809 | 1.067 | 0.0046 |
| 连续导航 | 单体船 | 通过 | 0.238 | 0.322 | 0.0203 |
| 连续导航 | 双体船 | 通过 | 0.147 | 0.266 | 0.0286 |

连续导航补测使用 NavigateThroughPoses，关闭辅助让行并加入 0.015 m 测距噪声和 20° 后方盲区。途经点无需停船。室内 SITL 的估计接近原始 rf2o，累计漂移明显，任务成功不能说明满足精确靠泊要求。单体船纯 rf2o 的量程对照中，改用 24 m 后定位偏差约 0.65 m，保留 16 m 默认值。单轮试验无法推断普遍差异。

双体船附加故障测试在返航出力后暂停本次启动的 rf2o，观测到双桨持续停推，PX4 外部位置和速度融合均退出。随后取消任务并恢复进程。本项只验证断流保护，未验证恢复后自动续航。

初测曾遇到 Nav2 控制器异常退出和 Gazebo 强制终止。回归脚本现在先请求 Nav2 生命周期管理器关闭，再通过独立分区的 Gazebo 服务关闭服务器。通过记录针对这一关停路径，未覆盖所有 GUI 关窗方式。

[主测试记录](g10/harbor.json) · [附加测试](g10/extra.json)。解包后独立构建两个包并复测隔离控制接口，未接入真实硬件。硬件控制入口、状态话题及人工授权见 [README](../../README.md)。硬件速度接口与 SITL 直接驱动接口应分别验证。

## 当前工作区回归

以下命令使用整理后的目录。复现 v0.3.0 归档时，请使用该标签自带的测试路径和启动说明。当前室内 SITL 默认启用陀螺仪辅助，历史 G10 数据对应未辅助版本。

在已加载工作区的仓库根目录执行。每次只运行一个 PX4 实例。默认清理测试目录，加 `--out /tmp/test_usv_result.json` 可保留结果与同名日志。

```bash
set -e
python3 tools/tests/test_control_bridge.py
for boat in catamaran monohull; do
  for mode in rf2o sitl indoor; do
    python3 tools/tests/test_port_acceptance.py --boat "$boat" --mode "$mode"
  done
  python3 tools/tests/test_port_acceptance.py --boat "$boat" --mode rf2o --through --no-guard --noise 0.015 --blind 20
done
python3 tools/tests/test_port_acceptance.py --boat monohull --mode rf2o --lidar-range 24
python3 tools/tests/test_port_acceptance.py --boat catamaran --mode indoor --drop-rf2o
```
