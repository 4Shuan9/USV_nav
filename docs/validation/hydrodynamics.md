# 双艇静水仿真与水动力回归

模型用于导航联调和控制器敏感性测试。质量、惯量、水动力系数与推进响应均未经过实船辨识。两艇的差异来自当前参数假设，不能据此给真实船型排名。原版 blueboat_750 不受影响。

## 运行

使用本项目的 ROS 2 Humble 与 Gazebo Sim 8 环境。编译需要 gz-sim8 开发库。双艇场景需要加载 usv_sim 的推进响应插件。

```bash
cd ~/USV_nav/ros2_ws
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/local_setup.bash
colcon build --packages-up-to usv_sim
source install/local_setup.bash
cd ..
python3 tools/tests/test_hydrodynamics.py
# 双艇自动控制演示
ros2 launch usv_sim control.launch.py demo:=true
# 或单独打开静水场景
gz sim -r sim/worlds/survey_pair.sdf
```

## 模型与标定

| 参数 | 双体艇 | 单体艇 |
|---|---:|---:|
| 总质量，含两个桨体 (kg) | 7.512 | 5.517 |
| 主体偏航惯量 (kg·m²) | 0.549 | 0.278 |
| 纵向、横向、垂向附加质量 (kg) | 0.52 / 5.4 / 6.2 | 0.47 / 3.1 / 4.0 |
| 纵向阻尼绝对值，线性 / 二次 (N·s/m, N·s²/m²) | 4 / 9 | 3.4 / 8 |
| 双桨中心距 (m) | 0.370 | 0.216 |

双体艇沿用两浮筒，单体艇按船壳截面划分五段等效浮力体。单体艇以 z=0 为设计水线，按浸水体积乘水密度、露出体积乘空气密度求和，扣除两桨质量后得到主体质量。碰撞体近似船壳，未拟合高速滑行或兴波阻力。

每艇的 model.sdf 集中设置惯量、附加质量、阻尼和推进参数。使用 Gazebo 默认 DART 与 SDF 1.10 的 fluid_added_mass 对角项。Hydrodynamics 只配置阻尼，避免重复计入附加质量。参考 [Gazebo Sim 8 水动力学与推进器](https://gazebosim.org/api/sim/8/underwater_vehicles.html)。

## 推力接口

沿用 /model/{艇名}/joint/motor_{侧别}_joint/cmd_thrust，艇名取 catamaran_750 或 monohull_750，侧别取 port 或 stbd。消息为 gz.msgs.Double，单位 N，按仿真时间持续刷新，建议 20 Hz。带 _drive 后缀的命名空间是插件内部输出，直接向其发布会绕开响应模型。

每桨指令限幅 ±5 N。绝对值不超过 0.15 N 时目标为零，其余区间线性映射至满量程，反推再乘 0.78。一阶时间常数 0.13 s。单侧超过 0.65 s 未收到指令时，该侧目标归零，推力逐渐衰减。改变死区或限幅时同步核对原生 Thruster 的上下限。

## 回归口径

测试在隔离分区运行，临时世界将两艇分开 20 m。先检查死区，再按各自阻尼补偿至 0.6 m/s，停推 8 s 统计净位移。回转采用左 0.4 N、右 4.6 N，取第 5–35 s 的轨迹拟合圆。Z 字测试以进入试验时的航向为基准，在 ±10° 交替切换 0.7 / 4.3 N 差速指令，持续 16 s。最后检查倒车和失联停推。以上为双桨艇工程回归，不是标准适航试验。

实船校准时先称重和测吃水，再测正反推力曲线与阶跃响应，随后用直航和滑行数据拟合纵向阻力与附加质量，最后用回转和 Z 字轨迹校核横向与偏航系数。

## 港口与静水模型

港口启动时按 1.80 / 0.75 的长度比缩放。质量和推力上限随长度比的三次方变化，转动惯量随五次方变化。速度控制器的纵向积分限幅取单桨推力上限的 40%，偏航积分限幅取单桨推力上限与两桨中心距乘积的 20%。停推或反馈超时后清除积分。港口 SITL 走独立的 PX4 Offboard 差速控制路径。

[静水回归数据](g9/bplus.txt) 对应 750 mm 模型。[港口验收](harbor.md) 对应 1.80 m 模型。两者使用不同的试验工况。
