# 陆空两栖机器人 · 控制方法与系统实现

> 一套执行器同时驱动 **4 个螺旋桨**与 **4 个车轮**的空-地两栖机器人：
> 摆臂 0° 时桨朝上可飞行，摆臂 ~34°（已实测 8/8；30° 为目标工作角，待确认轮子着地，机械行程 0~52°）时轮盘立起可地面行驶。
> 1 号舵机控制两侧摆臂角度，2 号舵机控制飞行/地面模式切换，二者完全解耦。
> 本项目完成从 **URDF 建模 → Gazebo 物理仿真 → PX4 飞控移植 → 实机验证** 的全链路实现。

---

## 一、核心贡献

### 突破一 · 仿真平台的可信度体系

不是「把模型跑起来」，而是建立了 **四层保真度递进 + 每层可验证判据** 的数字孪生：

| 层级 | 内容 | 验证判据（实测） |
|:---|:---|:---|
| **L1 几何** | URDF 11 link 建模，质量 0.6799 kg | 与实物称重对照 |
| **L2 接触** | mesh 碰撞体 → 3 box + 8 cylinder 代理 | 构建失败 **11 次 → 0 次**；静置 z = **0.0209996 m**（理论 0.021，误差 **0.4 µm**）|
| **L3 执行器** | `MulticopterMotorModel` 推力模型，TWR 反推 kT = 4.325e-7 | 满油起飞 a = **17.76 m/s²**（理论 19.62，差 9.5%）|
| **L4 传感器** | 补齐 `<imu>`/`<magnetometer>` 内部配置块 | STALE **4 次 → 0 次**；ARM 由 `TEMP_REJECTED` → **`ACCEPTED`** |
| **时间离散** | 4 ms → **1 ms** 步长 | 舵机力矩阈值 **0.80 → 0.48 N·m**（降 40%）；RTF = **0.996** |
| **整体** | 悬停 27 s | 高度 **±0.04 m**、水平漂移 **< 7 cm**、姿态 **±0.3°**、偏航 **0.3°** |

**三个反直觉结论**（均已实验证伪直觉）：

1. **传感器接口是隐性契约** —— 名字对、话题对还不够，缺 `<imu>` 内部配置块会导致全链路 STALE、电机指令恒为 0。
2. **坐标系手性差异会让单轴变正反馈** —— `CA_ROTORx_PY` 的 y 符号镜像导致起飞 0.2 s 内横滚炸到 **38°**、角速度 **481°/s**，而俯仰完全正常。
3. **粗步长通过接触穿透放大物理阻力** —— 同一舵机 1 ms 需 0.48 N·m、4 ms 需 0.80 N·m，是接触刚度问题而非数值格式问题。

### 突破二 · 单通道双语义下的电机双向驱动

4 个电机通道**同时**承载螺旋桨（单向 0..1 推力）与车轮（双向 −1..+1 速度），根本矛盾是**同一个物理通道有两种力学语义**。该矛盾分四层递进暴露：

```
L1 机械需求：滑移转向必须能倒车
     ↓
L2 协议层：DShot 单向 vs DShot 3D 双向（需 AM32/Bluejay 3D 固件）
     ↓
L3 分配层：CA_R_REV 与负推力截断冲突
     ↓
L4 编码层：DIS/MIN/MAX 值域与「未解锁」语义冲突
     ↓
L5 门限层：死区宽度 vs 控制分辨率
```

关键量化结果：

| 层 | 现象 | 根因 | 量化结果 |
|:---|:---|:---|:---|
| L3 | 满舵偏航几乎无效 | `CA_R_REV=15` 让 PX4 用负推力产生偏航差动，而地面侧输出整形把桨的负值截断为 0 | 偏航 **8 → 93 → 215 °/s**（三组对照）|
| L4 | **未解锁时以 0.625 m/s 满速倒车** | `DIS=0` 时「未解锁」与「满反转」编码成同一个数；且 `MIN/MAX/DIS` 是 `uint16_t [0,1000]`，写 −1 被静默拒绝 | 定案 `DIS=500`（中位=停）|
| **L5** | **左右打到底完全无输出** | ESC 死区 ±0.10 **大于**原地转向指令 ±0.0825 | 死区收窄到 ±0.015 后恢复 |

> **L5 的推导（本项目的设计准则）**
> $$w_{cmd}=1.5\ \text{rad/s}\ \Rightarrow\ \Delta v=w_{cmd}\cdot\tfrac{W}{2}=0.124\ \text{m/s}\ \Rightarrow\ control=\Delta v\cdot\tfrac{64}{0.04\times2400}=\pm0.0825$$
> 打满舵也只有满量程的 **8.25%**。因此：
> **抑制摇杆漂移的职责必须放在摇杆层（量级可达 0.12），ESC 层死区只做「真正归零」的兜底，且必须远小于系统最小控制指令。**

---

## 二、系统架构

```mermaid
graph TB
    subgraph 上位机
        QGC[QGroundControl<br/>虚拟摇杆 / 参数]
    end

    subgraph 飞控 PX4 v1.18
        CMD[MAVLink<br/>MANUAL_CONTROL 69]
        GD[ground_drive<br/>外部模式 ext1·1335 行]
        MIX[mixer_module<br/>输出映射]
        DS[dshot 驱动<br/>3D 双向]
        CTL[control_allocator<br/>让位开关]
    end

    subgraph 执行器
        ESC[AM32 4-in-1 电调<br/>3D mode]
        M[电机 ×4]
        S[摆臂舵机 ×2<br/>TIM15 CH1/2]
    end

    QGC -->|MAVLink| CMD --> GD
    GD -->|setpoint_config<br/>DirectActuators| CTL
    GD -->|actuator_motors| MIX --> DS --> ESC --> M
    GD -->|MAV_CMD_DO_SET_ACTUATOR 187| S

    subgraph 仿真 Gazebo Harmonic
        MUX[AirGroundMux<br/>自研 gz 插件·2033 行]
        GZP[MulticopterMotorModel<br/>推力模型]
        JPC[JointPositionController<br/>舵机 PID]
    end

    GD -.->|同一套代码| MUX
    MUX -.-> GZP
    MUX -.-> JPC
```

---

## 三、技术工作量

| 类别 | 项目 | 规模 |
|:---|:---|:---|
| **自研代码** | `ground_drive` 控制模块（cpp + hpp + yaml） | **1301 行** |
| | `AirGroundMux` Gazebo 插件（cpp + hpp） | **2033 行** |
| | 实机 airframe `4030_airground` | **218 行** |
| | Gazebo 模型 / 世界（sdf + config） | **1031 行** |
| **工具链** | Python 自动化脚本 **35 个** | **8665 行** |
| **文档** | 技术文档 **6 份** | **5713 行 / 213 个三级小节** |
| | **合计** | **≈ 17,000 行** |

### 实验规模

共完成 **35 项独立实验**，分为 6 类：

| 类别 | 项数 | 代表实验 |
|:---|:---:|:---|
| A · 仿真平台可信度 | 6 | 碰撞体代理、传感器契约 A/B、步长敏感性、零负载对照 |
| B · 推力模型 | 5 | kT 定标、起飞加速度验证、**四桨转向方向对照（700× 改善）** |
| C · 坐标系与布局 | 3 | **y 符号镜像**、磁力计链路对照、ENU→NED 镜像验证 |
| D · 舵机执行器 | 9 | 力矩阈值扫描、**两个极限环**、阶跃 vs 斜坡 |
| E · 地面驱动与双向 | 9 | **`CA_R_REV`×`KM` 三组对照**、值域陷阱、**转向成功率扫描** |
| F · 人机接口 | 3 | 摇杆三路对照、四种控制方式对比 |

完整实验台账见 **[`docs/PX4地面驱动方案.md`](docs/PX4地面驱动方案.md)**。

---

## 四、仓库结构

```
.
├── docs/                          ★ 6 份技术文档（合计 5700+ 行）
│   ├── Gazebo仿真与PID调参教程.md     建模与仿真的完整流程 + PID 传递函数分析
│   ├── PX4移植规格.md                 移植前调研与架构选型
│   ├── PX4移植实录.md                 移植过程与三大致命坑
│   ├── 摆臂舵机接入PX4实录.md         舵机全链路 + PID 整定 + 极限环
│   ├── PX4地面驱动方案.md       ★     控制方法主体（14 章 / 2086 行）
│   └── 命令手册.md                    全部可复现命令
│
├── px4_changes/                   ★ 对 PX4 的全部改动（自包含）
│   ├── ground_drive/                 地面驱动模块（1301 行）
│   ├── gz_plugins/airground_mux/     自研 Gazebo 插件（2033 行）
│   ├── gz/airground/                 PX4 侧模型与世界（含 meshes）
│   ├── 4030_gz_airground             仿真 airframe
│   └── *.patch                       与 PX4 主干的差异补丁
│
├── robot.urdf                     ★ 机器人本体模型（11 link）
├── robot_orig.urdf                    改造前原始备份
├── robot_world.sdf                    独立仿真世界（1 ms 步长）
├── meshes/                            视觉与碰撞用 STL
│
├── *.py                           35 个工具脚本（见下表）
├── *.sh                           启动 / 清理 / 回归脚本
├── qgc_actions/                   QGroundControl 自定义动作（16 个）
└── 50-stm32-dfu.rules + install_udev.sh    DFU 烧录 udev 规则
```

> **说明**：Python 脚本保留在根目录，因为 `build_px4_model.py` / `pid_sweep.py`
> 使用 `Path(__file__).parent` 定位 `robot.urdf`，移入子目录会破坏路径。

### 工具脚本一览

| 脚本 | 用途 |
|:---|:---|
| `build_px4_model.py` | **URDF → PX4 模型 + airframe + 世界生成器**（含 8 项自校验）|
| `verify.py` / `verify_steer.py` / `verify_reversible.py` | 端到端验证（直线 / 转向 / 双向）|
| `drift_full_test.py` | 34° 满/半油门 10 s 直线漂移实验 |
| `tilt_rollpitch_px4.py` | 0° vs 20° 横滚/俯仰权限对比 |
| `pid_sweep.py` | **PID 参数自动扫描**（复制成临时模型，不污染源文件）|
| `rot_check.py` | 四桨转向力矩量化 |
| `servo_test.py` / `servo_slider.py` / `servo_probe.py` | 舵机全链路测试与深度探针 |
| `px4_check.py` | 一键跑完 5 项仿真体检（≤75 s，自动清理）|
| `joystick_drive.py` | 实体遥控器直驱（读 `/dev/input/js0`）|
| `air_ground_ctrl.py` | 交互式状态机（摆臂 + 轮 + 桨协调）|
| `esc4way_probe.py` / `inav_cli.py` | 电调 4-way 接口探测 / INAV CLI |
| `flight_report.py` / `view_joints.py` / `aux_diag.py` / `yaw_test.py` | 日志分析与人机接口诊断 |

---

## 五、关键技术参数

### 机械构型

| 量 | 值 |
|:---|:---|
| 整机质量 | 0.6799 kg |
| 轴距 L / 轮距 W | 0.21 m / 0.165 m（52° 时实际 0.128 m；34° 时 0.172 m；30° 时 0.180 m）|
| 摆臂工作角 | 0°（飞行，桨朝上）/ 34°（已验证地面工作角，8/8）/ 30°（目标值，待确认轮子触地；机械行程 0~52°）|
| 轮半径 / 减速比 | 0.040 m / 64:1 行星减速 |
| 推重比 TWR | 3.0 |

### 控制参数（已实测定案）

| 参数 | 值 | 说明 |
|:---|:---|:---|
| `GD_YAW_GAIN` | 1.5 | 转向增益 [rad/s] |
| `GD_MAX_SPEED` | 1.2 | 最大地面速度 [m/s] |
| `GD_MAX_OMEGA` | 2400 | 电机满输出角速度 [rad/s] |
| `GD_STICK_DZ` | 0.15 | 摇杆死区（抑制回中偏置）|
| `DSHOT_3D_DEAD_L/H` | 985 / 1015 | ESC 侧归零死区（**必须远小于转向指令**）|
| `GD_SERVO_RATE` | 40 | 摆臂角外推速率 [deg/s] |
| 舵机 PID | p=5, i=3, d=0.2, i_max=±0.3, cmd_max=±3.0 | 配合 3 s 指令斜坡 |

### 硬件平台

| 部件 | 型号 |
|:---|:---|
| 飞控 | MicoAir H743 V2（STM32H743VIT6，BMI088+BMI270，SPL06，QMC5883L）|
| 电调 | AM32 4-in-1 55A（AT32F421，F4A_4IN1_F421 v2.19，**3D mode**）|
| 固件 | PX4 v1.18.0-beta1（自编译，FLASH 96.57%）|
| 舵机 | 1 号摆臂角 0.7 N·m + 20:1 蜗轮蜗杆（≈14 N·m）；2 号模式切换；输出 9/10（TIM15 CH1/2）|

---

## 六、快速开始

> 完整命令见 **[`docs/命令手册.md`](docs/命令手册.md)**

### 纯 Gazebo 仿真（不接 PX4）

```bash
gz sim -v 4 robot_world.sdf        # 暂停启动，便于观察
gz sim -v 4 -r robot_world.sdf     # 立即运行
gz sdf -p robot.urdf               # 语法 / 转换检查
```

### PX4 SITL 仿真

```bash
python3 build_px4_model.py         # 生成 PX4 模型 + airframe + 世界（含 8 项校验）
make px4_sitl gz_airground         # 启动
```

### 实机烧录

```bash
sudo ./install_udev.sh             # 一次性：DFU 免 sudo
cd ~/PX4-Autopilot
make micoair_h743-v2_default -j16
python3 Tools/px4_uploader.py build/micoair_h743-v2_default/micoair_h743-v2_default.px4
```

### 地面模式操作

```
# 10 路模式切换：187 param7=2 param1=+1 → 135°（地面），-1 → 45°（空中）
# 9 路摆臂角：  187 param7=1 param1=角度/26 - 1
commander mode ext1               # 进入地面模式（外部模式 1）
commander arm                     # 解锁
ground_drive status               # 查看摇杆 / 控制量 / 9 路摆臂角 / 10 路模式角
```

> QGC 里可直接用 `qgc_actions/AirArmActions.json` 的“摆臂 x°”和“模式：地面/空中”按钮；
> 前者 `param7=1`，后者 `param7=2`。

---

## 七、文档导航

| 想了解 | 看这里 |
|:---|:---|
| 怎么从 URDF 做到能跑的物理仿真 | [`docs/Gazebo仿真与PID调参教程.md`](docs/Gazebo仿真与PID调参教程.md) |
| 为什么选 PX4、怎么移植 | [`docs/PX4移植规格.md`](docs/PX4移植规格.md) · [`docs/PX4移植实录.md`](docs/PX4移植实录.md) |
| 舵机怎么接、PID 怎么调 | [`docs/摆臂舵机接入PX4实录.md`](docs/摆臂舵机接入PX4实录.md) |
| **地面驱动控制方法全貌** | [`docs/PX4地面驱动方案.md`](docs/PX4地面驱动方案.md) |
| 所有可复现命令 | [`docs/命令手册.md`](docs/命令手册.md) |

---

## 八、已知限制与后续工作

| 项 | 状态 |
|:---|:---|
| 摆臂在实际工作角下的轮距偏小，滑移转向权限不足 | 34° 已实测 W/L≈0.817（8/8）；30° 目标 W/L≈0.857（待确认触地）；仍建议加宽轮距至 ≥0.30 m |
| 模式切换与摆臂角均无到位反馈 | 9/10 路均靠指令时间外推（40 deg/s）；仿真中以 10 路指令角 45°/135° 代理 |
| 未解锁时 187 需 armed/prearmed 才生效 | 实机带桨禁止 prearmed；需拆桨/台架或独立 RC 通道切 10 路 |
| Position 模式需要位置估计，室内无 GPS/光流时不可用 | 地面模式（ext1）不依赖位置估计，已解耦 |

---

## 九、许可

本项目为科研/教学用途。第三方组件（PX4-Autopilot）遵循其原始 BSD-3-Clause 许可。
