# USV_nav 启动与接口

[构建与启动命令](../README.md) · [港口验收](validation/harbor.md) · [静水回归](validation/hydrodynamics.md)

## 港口仿真

统一使用 `ros2 launch usv_sim sim.launch.py`。默认双体船，切换单体船加 `boat:=monohull`。同一时间只启动一艘。旧命令中的 `port.launch.py` 由安装过程从同一份入口生成。

| 定位方式 | px4_sitl | indoor_mode | Nav2 里程计来源 |
| --- | --- | --- | --- |
| 室内激光 | false | true | 10 Hz rf2o |
| 室内融合 | true | true | 20 Hz rf2o 经角速度校正后送入 PX4 EKF2 |
| 室外融合 | true | false | PX4 GNSS / EKF2 |
| 仿真对照 | false | false | Gazebo 里程计 |

话题前缀为 `/catamaran` 或 `/monohull`。室内融合时，`scan` 进入 rf2o，原始结果保留在 `odom_rf2o`。节点 `port_rf2o.py` 按采样时间积分 `imu` 的角速度，校正相邻帧的位移方向，经 `odom_aided` 送入外部里程计桥。PX4 接口使用 `/port_sitl/fmu`，Nav2 使用艇名下的 `odom`。

辅助节点按港口初始航向为零设计。定位开始后，若相邻 IMU 采样间隔超过 0.2 s，节点会停止发布，需重启仿真。长时间积分仍可能漂移。使用 `gyro_aid:=false` 可对照原始 rf2o 输入。默认交通让行使用仿真位置，做纯激光避障测试时加 `traffic_guard:=false`。

## 分项调试

以下入口位于 `ros2_ws/src/usv_sim/launch/`，用 `ros2 launch usv_sim <文件名>` 运行。

| 文件 | 用途 |
| --- | --- |
| `basin.launch.py` | 单独预览港口环境 |
| `sensors.launch.py` | 双艇传感器和坐标变换 |
| `control.launch.py` | 双艇速度控制，加 `demo:=true` 运行演示 |
| `harbor.launch.py` | 双艇近岸测试场景 |
| `navigation.launch.py` | 双艇导航测试 |

`sim/models/` 存放船体与交通船。双艇静水模型长 0.75 m，港口入口按比例生成 1.80 m 船体。港口几何由 `basin.py` 生成，基础世界、贴图和 Gazebo 布局位于 `sim/worlds/`。旧木栈桥位于 `sim/legacy/`，仅保留本地素材，不参与安装。仿真包中的 `config/` 存放导航参数和行为树，`rviz2/` 存放显示配置。

## 实船

实船沿用 `usv_core` 的 `usv_comp.launch.py`、`usv_nav2.launch.py` 和 `usv_control.launch.py`。仿真专用的陀螺仪校正和自动解锁逻辑不进入实船启动流程。

## 回归测试

在已加载工作区的仓库根目录执行。仅在仿真环境运行。

```bash
python3 tools/tests/test_control_bridge.py
python3 tools/tests/test_hydrodynamics.py
python3 tools/tests/test_port_acceptance.py --boat monohull --mode indoor
python3 tools/tests/test_port_acceptance.py --boat catamaran --mode indoor
```

港口测试可选 `rf2o`、`indoor`、`sitl`，依次对应独立激光、室内融合、室外融合。历史验收记录位于 `docs/validation/g8/`、`g9/` 和 `g10/`。
