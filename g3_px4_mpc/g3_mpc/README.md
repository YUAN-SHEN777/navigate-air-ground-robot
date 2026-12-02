# 三代机带速着陆 MPC

适配 YUAN-SHEN777/-air-ground-robot 的提交 4a79e1b38757b9070c7d5d4043444206f74bfb75。控制区间从空中进近到首次轮缘几何接触。模型预测控制同时跟踪空间轨迹、接地前向速度和折展角。支持判定、撤桨、换挡和轮驱接管属于接触后的控制区间，需要与宿主程序交接。

## 先跑数值闭环

在本目录使用 Python 3.10+。

```sh
python3 -m pip install numpy scipy
python3 demo.py --speed 0.5 --csv my_result.csv
python3 check.py
```

默认样例在平地上沿东向以 0.5 m/s 进近。初始速度比参考低 10%。轨迹指定 2.4 s 时以 30° 折角触地。按 5 ms 插值检查轮缘穿过地平面的首次时刻。在本次离线验证中，首次触地约 2.56 s，沿线速度 0.501 m/s，法向接近速度 0.016 m/s，折角 29.92°。目标时刻与实际相差约 0.16 s。example.csv 为本次输出。check.py 还检查另外两条航向和速度、推力约束不可行时的退出以及控制交接。有 pymavlink 时额外检查实际二进制报文。

## 用你现有的 Gazebo 查看实时输出

启动仓库对应的 PX4 SITL / Gazebo Harmonic 场景并置于空中进近起始状态，在能导入 gz.transport13、gz.msgs10、NumPy、SciPy 的环境中执行：

```sh
python3 sitl_shadow.py plan_example.csv --touchdown 2.4
```

这个入口只读取 /airground/joint_state 和 /world/airground/pose/info，发布零条控制消息。运行时输出预测加速度和摆臂指令。它使用 airground_0 的世界位姿和两个实际关节角；速度由相邻 Gazebo 位姿按仿真时间差分。Gazebo 使用 ENU 世界坐标，平地默认为 z=0，可用 --ground-z 指定。plan_example.csv 以世界 x=0、y=0 为起点，应替换为与初始位姿一致的规划器轨迹。模型若已在地上，程序会立即报告几何接触。轨迹表列为 t,e,n,u,ve,vn,vu；单位 s、m、m/s。位置参考点为 base_link 原点。至少保留一个预测时域的后续点，使末端附近仍可采样。示例 CSV 在名义触地后短时延续下降参考，仅供有地面约束、首触地即交接的算例使用。

## 接入你们已有的规划器和 Offboard 主循环

repo_adapter.PlannerLoop 接收一个 MAVLink 发送函数和一个接管回调。下面是宿主侧调用约定。只读入口可单独运行。此回调式接法使用仓库已有的 pymavlink 连接；没有 ROS 2 依赖。

```python
import numpy as np
from controller import add_fold_reference
from repo_adapter import PlannerLoop

# link.mav.send 是 pymavlink 连接的发送函数。
loop = PlannerLoop(link.mav.send, transition_supervisor.take_over)
loop.start()  # 每次进入空中进近时调用一次
m = loop.control.mpc.m

# 下列代码由拥有 Offboard 控制权的宿主在每个 m.dt 周期调用。
future = sim_time + m.dt * np.arange(1, m.steps + 1)
positions, velocities = planner.sample_enu(future)
preview = add_fold_reference(positions, velocities, future, planned_touchdown_time)
status = loop.tick(base_position_enu, base_velocity_enu, gz_quaternion_xyzw,
                   [left_arm_rad, right_arm_rad], preview, desired_yaw_enu,
                   flight_controller_boot_ms, telemetry_fresh=state_is_fresh,
                   owns_airborne_offboard=offboard_and_propeller_mode_confirmed,
                   wheel_contact=any_measured_wheel_contact, ground_z=flat_floor_z,
                   touchdown_in=planned_touchdown_time - sim_time)
```

宿主应提供新鲜且同一时间基准的状态，预送设定值、确认 Offboard 已获控，按周期维持消息流。参数 desired_yaw_enu 从东向逆时针计，以弧度输入。适配器发 LOCAL_NED 速度设定值和加速度前馈，并将 ENU 航向转为 NED。摆臂使用本仓库修改版 MAV_CMD_DO_SET_ACTUATOR (187)，param7=1 选第 9 路，param1=角度/26−1。52° 是仓库输出映射满量程，MPC 指令限幅为 50°。第 10 路负责传动模式，由接管程序单独管理。

第一次物理接触、预测轮缘到达平面、输入丢失、失去空中控制权或者优化不可行，都会触发 take_over(reason) 并结束本轮进近。宿主应当在回调中接续控制指令。单侧触地时仍需稳定姿态，确认持续支撑后再撤桨；几何高度过零本身不能用作入轮档许可。若 Gazebo 中的首次接触可能发生在机身或桨上，宿主也应监测相应碰撞并接管。实时入口默认地形为平面。

## 模型与边界

- 状态为 ENU 位置、速度和机翼折角。决策量为三轴净加速度和折展角速度。采用 0.1 s 控制步长、12 步时域，每两个预测步共享一个输入；每个实际控制周期重新求解。对加速度、角速度、角度、总推力、未来轮缘距离及接近速度施加约束。接地时刻用软代价约束，允许有时间偏差。
- 仿真质量 0.6798608 kg 取自 SDF 中 11 个 link 质量之和。桨侧总静态上界按四个正向电机系数 5.002070e−6 和最大角速度 1000 rad/s 计算得 20.00828 N。近似约束为 m‖a+g‖ ≤ T_max cosφ。它忽略差动推力余量、电机滞后、地效和机体角动力学。项目内层的实际控制分配和推力标定仍需 SITL 验证。CAD 的 0.8285 kg 可作独立质量工况。
- 平衡状态下，基座触地高度近似为 0.1225 sinφ + 0.042 cosφ − 0.021 米。计算用到了 82.5 mm 的横向力臂、40 mm 的轮半径、轮缘轴向偏置以及 21 mm 的铰轴高度。在线入口对四个轮胎圆柱分别应用实际左右折角和基座四元数，取最低点；预测时按当前姿态与轮缘位置局部线性化。假设短时域内两侧增量相同且姿态变化小，不能代表大侧倾与坡地工况。
- 50°/s 取自用户给的带载全行程约 1 s，只作同步折展的初始速率限制。HS1212 HV 和 5∶1 蜗轮蜗杆的堵转、死区、背隙、供电与热限制未建模。输入是蜗轮输出端机翼角，5 倍传动比不再乘进关节命令。预测约束的 2 mm 接触容差、0.08 m/s 接近速度参数、加速度上限和各个代价权重均为首版调参值。首次接触判定采用地平面实际零高度。
- 正常进近默认不允许上折。上折增强偏航或修改实机混控需要独立模型。离线 demo 是运动学闭环，PX4、陀螺仪、真实舵机和轮地摩擦未参与该测试。
- 此仓库的 AirGroundMux 在桨档持续写 JointVelocityCmd=0，轮档切换由第 10 路命令触发，未模拟独立左右锁止和换挡空挡期。因此原模型不能用来确认滚动损速、换挡冲击和反拖能力。若要验证这些指标，应在仿真中过渡为桨侧卸载、轮侧自由滚动/反拖、轮驱接管，并统一轮关节写入源。ground_drive 入模式还有 landed / 模式舵机估计及分配器的交接条件。

代码依据：[模型 SDF](https://github.com/YUAN-SHEN777/-air-ground-robot/blob/4a79e1b38757b9070c7d5d4043444206f74bfb75/01-simulation/gz-model/airground/model.sdf) · [AirGroundMux](https://github.com/YUAN-SHEN777/-air-ground-robot/blob/4a79e1b38757b9070c7d5d4043444206f74bfb75/01-simulation/gz-plugin/AirGroundMux.cc) · [PX4 Offboard 接口](https://docs.px4.io/main/en/flight_modes/offboard.html)
