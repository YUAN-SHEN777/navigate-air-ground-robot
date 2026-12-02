#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
生成 PX4 专用的 Gazebo 模型（airground）
========================================
把我们的 robot.urdf 转成 PX4 能驱动的 Gazebo 模型，输出到：
    /home/yuan/PX4-Autopilot/Tools/simulation/gz/models/airground/
       ├── model.config
       ├── model.sdf
       └── meshes/

⚠️⚠️ 重建命令（必须带 CA_R_REV=15）⚠️⚠️
------------------------------------------------------------------
    cd "robot_urdf (4)"
    CA_R_REV=15 python3 build_px4_model.py

    CA_R_REV 决定 PX4 的电机输出编码，进而决定 mux 的 prop_zero_offset：
        CA_R_REV=0  → PROP_ZERO=0     （output = 1000·c）
        CA_R_REV=15 → PROP_ZERO=500   （output = 500 + 500·c）
    当前部署 & 已验证的配置是 **CA_R_REV=15 / prop_zero_offset=500**。
    不带这个环境变量重建，会静默生成 prop_zero_offset=0，
    把桨的差动行程砍掉一半（表现为偏航权限骤降），且不会报错。

    另外：`gz sdf -p` 转换时会丢掉所有 XML 注释，所以重新生成后
    model.sdf 里的注释会消失（功能不受影响）；部署版里的注释是手工补的。
------------------------------------------------------------------

做了这些改造（对照 PX4 源码硬编码的契约）：
  1. 根 link  base      → base_link      （IMU 话题里硬编码了 link/base_link/）
  2. 舵机关节 joint1/2  → servo_0/1      （PX4 源码里是 "servo_" + i）
  3. 舵机话题 → /model/<实例名>/servo_0, servo_1
  4. 电机插件改成 x500 的写法（无 robotNamespace，相对话题名）
     并重新定标为 PX4 的量纲：
        maxRotVelocity  3400 → 1000
        motorConstant   4.325e-7 → 5.0e-6
        momentConstant  2.163e-8 → 2.5e-7
  5. base_link 上挂 IMU / 磁力计 / 气压计（名字必须精确匹配 PX4）
  6. mesh 路径改成 model://airground/meshes/...

用法：python3 build_px4_model.py
再跑：cd /home/yuan/PX4-Autopilot && PX4_GZ_HEADLESS=1 make px4_sitl gz_airground
"""
import math
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC_URDF = HERE / "robot.urdf"
SRC_MESHES = HERE / "meshes"

PX4 = Path("/home/yuan/PX4-Autopilot")
MODEL_DIR = PX4 / "Tools/simulation/gz/models/airground"
AIRFRAME = PX4 / "ROMFS/px4fmu_common/init.d-posix/airframes/4030_gz_airground"

MODEL_NAME = "airground"
INSTANCE = f"{MODEL_NAME}_0"        # px4_instance=0 → 实例名 airground_0

# ---- 自定义仿真世界（见 world_sdf() 里的说明）----
# PX4 自带的 default.sdf 地面摩擦是默认值 1.0，与我们轮子的 0.4 配不上，
# 会让有效摩擦从 0.4 涨到 0.63，导致 0.7 N·m 舵机折不动摆臂。
# 必须与 robot_world.sdf 保持一致，否则"独立模式能折、PX4 折不动"。
WORLD_NAME = MODEL_NAME
GROUND_MU = 0.4
WORLD_OUT = PX4 / f"Tools/simulation/gz/worlds/{WORLD_NAME}.sdf"

# ---- 模型初始位姿 ----
# ⚠️⚠️ 必须给，否则模型根节点默认 pose 是 z=0，整个机身会【刷进地面里】。
# 实测（2026-10-12）：
#     不给 pose → base_link z = 0.0000（机身碰撞盒埋地 21 mm！）
#     独立模式 robot_world.sdf 里专门写了 pose z=0.05 → base_link z = 0.0210（正常）
# 后果：求解器为消解穿透持续施加巨大接触力，把摆臂死死的夹住，
#       0.7 N·m 舵机根本挣不开（看起来像"接上 PX4 就折不动了"）。
SPAWN_POSE = "0 0 0.05 0 0 0"

# ---- 舵机增益覆盖（诊断用）----
# 形如 SERVO_GAINS="d_gain=0,p_gain=1"，用于调舵机 PID。
# 不设 = 保持 URDF 原值（p=5 i=3 d=0.2）。
_ov = {}
for _kv in (os.environ.get("SERVO_GAINS") or "").split(","):
    if "=" in _kv:
        _k, _v = _kv.split("=", 1)
        _ov[_k.strip()] = _v.strip()
SERVO_GAINS = _ov

# ---- 重力覆盖（诊断用）----
# ⚠️ 教训：用"把 spawn 高度调高"来模拟零负载是【无效】的！
#    脚本等待期间机器人早就自由落体落地了（z=2.0 只需 0.64 s）。
#    要真正做零负载测试，必须把重力设为 0，让机器人永久悬浮。
# 用法：GRAVITY="0 0 0" python3 build_px4_model.py
GRAVITY = os.environ.get("GRAVITY") or None

# 注：排查 4 ms 卡死时试过这些，实测【全部无效】，已移除，勿重走：
#     · ODE 接触 <contact><ode><min_depth>（0.0005/0.001/0.002 都是 0.00°）
#     · 换物理引擎 dartsim（PHYSICS_TYPE）→ 仍失败
#     · 关节 <dynamics><damping> 置 0（SERVO_DAMPING）→ 仍失败
#     · 覆盖 PID 增益（SERVO_GAINS=d_gain=0,i_gain=0）→ 仍失败

# ---- 物理步长（⚠️ 舵机能否工作取决于它）----
# ⚠️⚠️ 2026-10-13 定性：PX4 世界默认 max_step_size = 0.004 s (250 Hz)，
#   而独立模式 robot_world.sdf 是 0.001 s (1000 Hz)。实测：
#       step = 0.004 s  → 摆臂【完全不动】(servo_0 = 0.00°)
#       step = 0.001 s  → 摆臂【正常折到 52.00°】，零稳态误差
#   机制：粗步长下【地面接触的穿透更深】→ 引擎消解穿透的恢复力更大
#         → 摆臂要克服的等效阻力被抬高 1.65 倍（0.48 → 0.80 N·m）
#         → 0.7 N·m 的舵机刚好推不动。
#   证据：零重力（无接触）时 4 ms 完全正常；纯 P 控制 4 ms 也失败。
#   力矩阈值实测：1 ms 需 ≈0.48 N·m；4 ms 需 ≈0.80 N·m。
#   所以必须用 1 ms（RTF 实测 0.996，几乎零代价）。
STEP_SIZE = (float(os.environ["STEP_SIZE"])
             if os.environ.get("STEP_SIZE") else 0.001)

# ---- PX4 量纲下的电机定标（已实测 PX4 输出 0~1000）----
MAX_ROT = 1000.0
TWR = 3.0
KG = 0.67986
G = 9.81
KT = TWR * KG * G / 4 / MAX_ROT ** 2          # = 5.00e-6
KM = KT * 0.05                                 # KM(力矩/推力比) = 0.05

# ---- 诊断开关：临时放大摆臂舵机的力矩上限 ----
# URDF 里 servo_0/1 的 <limit effort> = 0.7 N·m（真实舵机规格，忠实移植）。
# 实测【真实所需力矩 ≈0.48 N·m】（1 ms 步长下扫描得到），余量 46%。
# 把这个值临时调大可用于验证"是不是力矩不足"（比如 4 ms 卡死时 1.0 就能折）。
#   None  = 保持 URDF 原值（默认，忠实移植）
# 用法：SERVO_EFFORT=3.0 python3 build_px4_model.py
SERVO_EFFORT_OVERRIDE = (float(os.environ["SERVO_EFFORT"])
                         if os.environ.get("SERVO_EFFORT") else None)

# ---------------------------------------------------------------------------
# SERVO_SRC —— 舵机信号源切换（默认 301 = DO_SET_ACTUATOR）
#   用法：SERVO_SRC=aux1 python3 build_px4_model.py
#   301 = Peripheral_via_Actuator_Set 1 → MAV_CMD_DO_SET_ACTUATOR(187) 驱动
#   407 = RC_AUX1                      → manual_control_setpoint.aux1 驱动
#
# ⚠️ 必须在 airframe 里写死！运行时 param_set 不可靠：
#    mixer_module.cpp: MixingOutput::updateSubscriptions()
#        if (!_need_function_update || _armed.armed) return false;
#    解锁后函数重映射直接被丢弃。
#
# ⚠️ 两者互斥：切到 407 后 DO_SET_ACTUATOR / actuator_test -f 301 就不管用了。
# ---------------------------------------------------------------------------
SERVO_FUNC = {"aux1": 407}.get(os.environ.get("SERVO_SRC", "").lower(), 301)

# ---------------------------------------------------------------------------
# 诊断开关：CA_R_REV / EC_DIS（默认 REV=0、DIS=0）
#   用法：
#     CA_R_REV=15 python3 build_px4_model.py              # 恢复"可反转"标志
#     CA_R_REV=15 EC_DIS=500 python3 build_px4_model.py   # 旧的地面双向配置
#   默认值（0/0）对应【单向推力、未解锁输出 0】的飞行配置。
# ---------------------------------------------------------------------------
REV_FLAG = int(os.environ.get("CA_R_REV") or 0)
EC_DIS = int(os.environ.get("EC_DIS") or 0)

# ⚠️⚠️ prop_zero_offset 【必须与 CA_R_REV 配对】！⚠️⚠️
#   PX4 的输出编码随 reversible_mask 变：
#       CA_R_REV=0  → output = 1000·c                 （c ∈ [0,1]）
#       CA_R_REV=15 → output = 500 + 500·c            （c ∈ [-1,1]，中位 500）
#   mux 侧 raw = (output − prop_zero_offset) / (1000 − prop_zero_offset)
#   配错了不会报错，只会把可用行程默默砍掉一半 → 偏航权限骤降。
#   所以：REV=0 → PROP_ZERO=0；REV=15 → PROP_ZERO=500。
PROP_ZERO = int(os.environ.get("PROP_ZERO") or REV_FLAG and 500 or 0)

# ---------------------------------------------------------------------------
# MOTOR_MODEL —— 用哪个推力模型
#   airground （默认）= 自写的 airground::AirGroundMotor，推力带符号
#   stock             = Gazebo 自带的 MulticopterMotorModel
#
#   ⚠️ 自带模型的推力是 F = kT·ω²，平方把符号吃掉了 —— 负转速仍然向上推。
#      PX4 在 CA_R_REV=15 时会发负推力来产生偏航差动，仿真却做不到，
#      实测摆臂 0° 的偏航峰值因此从 40 掉到 26 °/s。
#      自写插件改成 F = kT·ω·|ω|，方向随符号走。
#
#   REV_THR_FRAC = 反转推力比例（真实螺旋桨约 0.4，与 PX4 的
#                  CA_REV_THR_FRAC 默认值一致）。
# ---------------------------------------------------------------------------
MOTOR_MODEL = (os.environ.get("MOTOR_MODEL") or "airground").lower()
REV_THR_FRAC = float(os.environ.get("REV_THR_FRAC") or 0.4)

# ---- IMU 陀螺振动底噪（可切换，默认 = 2026-12-02 定案值）----------------
# 为什么需要它：PX4 的 land detector 用 gyro/accel 的【高频抖动】判断“是否在动”。
# 仿真地面光滑、桨不转时抖动≈ 0 -> at_rest=True -> EKF 零速更新(ZUPT)
# -> 速度焊死 0 / 位置冻结 / 每 ~8 s 跳 2.5 m。加底噪后 at_rest 恒 False。
#
#   GYRO_NOISE=0.025        （默认）地面速度闭环可用，悬停 roll/pitch 幅度 0.6°->1.0°
#   GYRO_NOISE=0.0008726646 原始值：悬停更稳，但地面 EKF 会被 ZUPT 冻结
#
# 依赖它的实验：experiments/002-ground-speed（速度闭环）、004-nav（导航）
GYRO_NOISE = float(os.environ.get("GYRO_NOISE") or 0.025)

# IMU 传感器采样率。物理步长是 1 ms（1000 Hz）。
#
# ⚠️⚠️ 必须 = 物理步长，否则大冲击事件下会混叠 ⚠️⚠️
#   2026-12 实测（experiments/001-touchdown）：update_rate=250（4 ms）时，
#   摆臂 34°/0.7 s 折展瞬间加速度计积分出 +0.35 m/s 的假“向下”速度，
#   EKF vz 从 +0.15 跳到 +0.45（真值 −0.7，符号相反）→ 速度环反着加油门
#   → 机身反升 1.5 m → 模块的 above 一直高于 AT_CUT_H → 断桨/接轮永远切不进。
#   改成 1000 后：折展处 IMU 积分误差 1.22 → 0.36 m/s，反升消失，触地一次跑通。
#   CPU 代价：PX4 负载 20.0% → 22.6%。
#   （PX4 侧 delta_velocity_dt 仍 4 ms，变的是“4 个 1 ms 精确样本求和”）
#
#   只有排查古问题时才用 IMU_RATE=250 复现旧行为。
IMU_RATE = int(os.environ.get("IMU_RATE") or 1000)

# ---- 舱体几何（前文已算）----
ROTORS = [("joint3", "link1", "前左", 0),
          ("joint4", "link2", "前右", 1),
          ("joint5", "link3", "后左", 2),
          ("joint6", "link4", "后右", 3)]

SENSORS = """
      <!-- ⚠️ 绝对不能写 <topic>！PX4 靠【默认话题路径】订阅：
             /world/<world>/model/<model>/link/<link>/sensor/<sensor>/<type>
           一旦自定义 <topic>，路径被改掉，PX4 就收不到了（踩过这个坑）

           下面的配置子元素（<imu>/<magnetometer>/<air_pressure>）与 PX4 官方
           x500 模型【逐字节一致】。之前试过只写名字+频率的"裸"传感器，结果
           PX4 一直报 STALE，所以这里保留完整配置。 -->
      <sensor name="air_pressure_sensor" type="air_pressure">
        <gz_frame_id>base_link</gz_frame_id>
        <always_on>1</always_on>
        <update_rate>50</update_rate>
        <air_pressure>
          <pressure>
            <noise type="gaussian">
              <mean>0</mean>
              <stddev>3</stddev>
            </noise>
          </pressure>
        </air_pressure>
      </sensor>
      <sensor name="magnetometer_sensor" type="magnetometer">
        <gz_frame_id>base_link</gz_frame_id>
        <always_on>1</always_on>
        <update_rate>100</update_rate>
        <magnetometer>
          <x>
            <noise type="gaussian">
              <stddev>0.0001</stddev>
            </noise>
          </x>
          <y>
            <noise type="gaussian">
              <stddev>0.0001</stddev>
            </noise>
          </y>
          <z>
            <noise type="gaussian">
              <stddev>0.0001</stddev>
            </noise>
          </z>
        </magnetometer>
      </sensor>
      <sensor name="imu_sensor" type="imu">
        <gz_frame_id>base_link</gz_frame_id>
        <always_on>1</always_on>
        <update_rate>250</update_rate>
        <imu>
          <angular_velocity>
            <x>
              <noise type="gaussian">
                <mean>0.0</mean>
                <stddev>0.025</stddev>
              </noise>
            </x>
            <y>
              <noise type="gaussian">
                <mean>0.0</mean>
                <stddev>0.025</stddev>
              </noise>
            </y>
            <z>
              <noise type="gaussian">
                <mean>0.0</mean>
                <stddev>0.025</stddev>
              </noise>
            </z>
          </angular_velocity>
          <linear_acceleration>
            <x>
              <noise type="gaussian">
                <mean>0.0</mean>
                <stddev>0.00637</stddev>
              </noise>
            </x>
            <y>
              <noise type="gaussian">
                <mean>0.0</mean>
                <stddev>0.00637</stddev>
              </noise>
            </y>
            <z>
              <noise type="gaussian">
                <mean>0.0</mean>
                <stddev>0.00686</stddev>
              </noise>
            </z>
          </linear_acceleration>
        </imu>
      </sensor>
      <sensor name="navsat_sensor" type="navsat">
        <gz_frame_id>base_link</gz_frame_id>
        <always_on>1</always_on>
        <update_rate>30</update_rate>
      </sensor>
"""

# 把陀螺噪声换成可配置值（上面的模板里写的是默认值 0.025）。
# 只替换 <stddev>0.025</stddev>，不会碰到加速度(0.00637/0.00686)、
# 磁力计(0.0001)、气压计(3) 以及 <timeConstantDown>0.025</timeConstantDown>。
SENSORS = SENSORS.replace("<stddev>0.025</stddev>",
                          f"<stddev>{GYRO_NOISE}</stddev>")
# 只替换 imu_sensor 那一段里的 update_rate（它前面紧跟 <always_on>）
SENSORS = SENSORS.replace(
    "<always_on>1</always_on>\n        <update_rate>250</update_rate>",
    f"<always_on>1</always_on>\n        <update_rate>{IMU_RATE}</update_rate>")


def log(msg):
    print(f"  {msg}")


# ============================================================ 0. 空-地切换插件

def revthrust_plugin_block(link, idx):
    """airground::ReverseThrust 的 <plugin> XML（只补负转速那部分推力）。

    ⚠️ 原厂 MulticopterMotorModel 仍然保留，负责：
         · 关节转速（视觉）
         · 正推力 F = kT·ω²
         · 反扭矩 M = kM·ω²
    本插件只补一件事：ω < 0 时把原厂那个【向上】的推力改成【向下】的反向推力。

    为什么不自己把整个推力模型重写一遍？
      实测：自己施加反扭矩会让 dartsim 的 ODE 碰撞检测在 45 s 后崩掉
      （ODE INTERNAL ERROR 1, collision_space.cpp:460）；把 momentConstant
      置 0 就不崩。所以力矩那一半交还给原厂插件。
    """
    return f"""<plugin name='airground::ReverseThrust' filename='{MODEL_DIR}/libairground_revthrust.so'>
      <linkName>{link}</linkName>
      <motorConstant>{KT:.6e}</motorConstant>
      <maxRotVelocity>{MAX_ROT:.1f}</maxRotVelocity>
      <timeConstantUp>0.0125</timeConstantUp>
      <timeConstantDown>0.025</timeConstantDown>
      <commandSubTopic>command/motor_speed</commandSubTopic>
      <actuator_number>{idx}</actuator_number>
      <reverse_thrust_fraction>{REV_THR_FRAC}</reverse_thrust_fraction>
      <prop_zero_offset>{PROP_ZERO}</prop_zero_offset>
      <prop_span>{(1000 - PROP_ZERO) if PROP_ZERO > 0 else 1000}</prop_span>
    </plugin>"""


def mux_plugin_block():
    """AirGroundMux 的 <plugin> XML（插在第一个 MulticopterMotorModel 之前）。

    这个插件是整个「空地一体」的核心：它监听舵机角度，在空/地两种模式间
    切换 4 路电机指令的去向。
        · 空中：指令 → 桨（MulticopterMotorModel）
        · 地面：指令 → 轮（joint7..10 的 JointVelocityCmd）

    ⚠️ prop_zero_offset 必须与 CA_R_REV 配对（见文件头注释）：
        CA_R_REV=0  → 0（output = 1000·c）
        CA_R_REV=15 → 500（output = 500 + 500·c）
        配错了不会报错，只会把桨的差动行程默默砍掉一半 → 偏航权限骤降。
    """
    return f"""<plugin name='airground::AirGroundMux' filename='{MODEL_DIR}/libairground_mux.so'>
      <servo_joint>servo_0</servo_joint>
      <mode_air_deg>45</mode_air_deg>
      <mode_ground_deg>135</mode_ground_deg>
      <!-- 档位舵机 45°→135° 的实际行程时间。行程期间桨**继续被驱动**，
           走完才切到轮。写 0 恢复旧的“按指令角瞬时切换”行为（187 一发就断桨）。-->
      <mode_travel_s>1.0</mode_travel_s>
      <wheel_joints>joint7 joint8 joint9 joint10</wheel_joints>
      <!-- joint7/9（link9 左臂）轴 = 0 0 -1，joint8/10（link10 右臂）轴 = 0 0 +1。
           摆臂 34° 时四个轮的轴在 body 系为 (0,+0.539,±0.842)，y 分量相同 →
           四个轮同号就是同向滚动。按 v_center = ω×(0,0,+R) 算，四个都取 +1。
           ⚠️ 不要因为“关节轴镜像”就自动把左右写成反号：那是错的，会变成原地抳转。-->
      <wheel_signs>1 1 1 1</wheel_signs>
      <gear_ratio>64</gear_ratio>
      <motor_max_omega>{MAX_ROT:.0f}</motor_max_omega>
      <wheel_max_omega>2400</wheel_max_omega>
      <zero_offset>500</zero_offset>
      <half_span>500</half_span>
      <prop_zero_offset>{PROP_ZERO}</prop_zero_offset>
    </plugin>"""


# ============================================================ 1. URDF 改造

def transform_urdf(text):
    orig = text
    n_base = orig.count('"base"')

    # ① 根 link: base → base_link
    text = re.sub(r'name="base"', 'name="base_link"', text)
    text = re.sub(r'link="base"', 'link="base_link"', text)
    # ⚠️⚠️ 别忘了 <gazebo reference="base">！
    #    它不是 name= 也不是 link=，上面两行都改不到 →
    #    转 SDF 时匹配不到 link，<self_collide>false</self_collide> 会被【静默丢掉】
    #    → base_link 自碰撞保持默认【开启】→ 摆臂转到一半就撞上机身卡死。
    #    （2026-10-12 定性：这就是"独立模式能折、接上 PX4 折不动"的真凶）
    n_ref = len(re.findall(r'reference="base"', text))
    text = re.sub(r'reference="base"', 'reference="base_link"', text)
    log(f"① link base → base_link   （{n_base} 处引用；含 reference= {n_ref} 处）")

    # ② 舵机关节: joint1/2 → servo_0/1（用词边界，避免误伤 joint10）
    for old, new in (("joint1", "servo_0"), ("joint2", "servo_1")):
        pat = rf'(?<![\w]){old}(?![\w])'
        n = len(re.findall(pat, text))
        text = re.sub(pat, new, text)
        log(f"② {old} → {new}        （{n} 处）")

    # ③ 舵机话题：两个插件原本共用 /cmd/arm_angle（保证同步）。
    #    这里【继续保持共用一个话题】—— 都指向 PX4 的 servo_0 输出。
    #
    #    为什么不拆成 servo_0 / servo_1 两路独立话题？
    #      · 本项目的硬性要求："两个舵机必须同时运动、角度相同"
    #      · 拆成两路后，同步性依赖 PX4 给两路发完全相同的值 —— 多一个出错点
    #      · 共用一路 → 两侧物理上共享同一指令源，【不可能失步】
    #    对应 airframe 里只分配 SIM_GZ_SV_FUNC1（SV_FUNC2 保持禁用）
    cnt = [0]

    def servo_topic_sub(m):
        cnt[0] += 1
        return f'<topic>/model/{INSTANCE}/servo_0</topic>'

    text = re.sub(r'<joint_name>servo_[01]</joint_name>\s*\n\s*'
                  r'<topic>/cmd/arm_angle</topic>',
                  lambda m: re.sub(r'<topic>[^<]*</topic>', servo_topic_sub, m.group(0)),
                  text)
    log(f"③ 舵机话题 → 两个舵机共用 /model/{INSTANCE}/servo_0  （{cnt[0]} 个）")

    # ③a 诊断用：覆盖舵机 PID 增益，分离"哪一项在粗步长下失效"
    if SERVO_GAINS:
        def servo_gain_patch(m):
            b = m.group(0)
            for k, v in SERVO_GAINS.items():
                b = re.sub(rf'<{k}>[^<]*</{k}>', f'<{k}>{v}</{k}>', b)
            return b

        text = re.sub(r'<plugin filename="gz-sim-joint-position-controller-system".*?</plugin>',
                      servo_gain_patch, text, flags=re.S)
        log(f"③a ⚠️ 诊断：舵机增益覆盖 {SERVO_GAINS}")

    # ③b 诊断用：临时放大摆臂舵机的力矩上限（默认 None = 不动）
    if SERVO_EFFORT_OVERRIDE is not None:
        n = [0]

        def joint_block(m):
            """只改包含 servo_0 / servo_1 的 <joint> 块
            ⚠️ URDF 里 limit 用的是【属性】effort="0.7"，
               不是子元素 <effort>0.7</effort>（这里踩过一次）"""
            b = m.group(0)
            if "servo_0" in b or "servo_1" in b:
                nb, k = re.subn(
                    r'effort="[^"]*"',
                    f'effort="{SERVO_EFFORT_OVERRIDE}"', b)
                n[0] += k
                return nb
            return b

        text = re.sub(r"<joint\b.*?</joint>", joint_block, text, flags=re.S)
        log(f"③b ⚠️ 诊断：舵机 effort → {SERVO_EFFORT_OVERRIDE} N·m （{n[0]} 处）")
    else:
        log("③b 舵机 effort 保持 URDF 原值（0.7 N·m）")

    # ④ 电机插件：套用 x500 的写法 + 重新定标
    def motor_fix(m):
        b = m.group(0)
        b = re.sub(r'\s*<robotNamespace>[^<]*</robotNamespace>', '', b)
        b = re.sub(r'<commandSubTopic>[^<]*</commandSubTopic>',
                   '<commandSubTopic>command/prop_speed</commandSubTopic>', b)
        b = re.sub(r'<maxRotVelocity>[^<]*</maxRotVelocity>',
                   f'<maxRotVelocity>{MAX_ROT}</maxRotVelocity>', b)
        b = re.sub(r'<motorConstant>[^<]*</motorConstant>',
                   f'<motorConstant>{KT:.6e}</motorConstant>', b)
        b = re.sub(r'<momentConstant>[^<]*</momentConstant>',
                   f'<momentConstant>{KM:.6e}</momentConstant>', b)
        # ⚠️ rotorVelocitySlowdownSim 必须为 1！
        #    这个参数本意是“让画面里的桨转慢一点不刺眼”，但 Gazebo 的
        #    MulticopterMotorModel 在算【反扭矩】时用的是【关节实际转速】
        #    （已经除过 slowdown），于是 τ = kM·(ω/N)²，被缩小 N² 倍。
        #    而推力用的是完整转速 ω，所以飞机能正常飞，但偏航权限几乎为零。
        #    实测（2026-10-31，PX4 SITL）：
        #        slowdown=10 → 摆臂 0° 偏航峰值  5 °/s
        #        slowdown= 1 → 摆臂 0° 偏航峰值 40 °/s（提升 8 倍）
        b = re.sub(r'<rotorVelocitySlowdownSim>[^<]*</rotorVelocitySlowdownSim>',
                   '<rotorVelocitySlowdownSim>1</rotorVelocitySlowdownSim>', b)
        return b

    BLK = re.compile(r'<plugin filename="gz-sim-multicopter-motor-model-system"'
                     r'.*?</plugin>', re.S)
    n_motor = len(BLK.findall(text))
    text = BLK.sub(motor_fix, text)
    log(f"④ 电机插件改用 x500 写法并重新定标  （{n_motor} 个）")
    log(f"    maxRotVelocity={MAX_ROT}  motorConstant={KT:.3e}  "
        f"momentConstant={KM:.3e}  slowdownSim=1")

    # ④b 追加反向推力修正插件（MOTOR_MODEL=stock 时不加）
    if MOTOR_MODEL == "airground":
        rotors = iter(ROTORS)

        def add_revthrust(m):
            _jn, ln, _tag, i = next(rotors)
            return m.group(0) + "\n    " + revthrust_plugin_block(ln, i)

        text, n = re.subn(
            r'<plugin filename="gz-sim-multicopter-motor-model-system".*?</plugin>',
            add_revthrust, text, flags=re.S)
        so = MODEL_DIR / "libairground_revthrust.so"
        log(f"④b 追加 airground::ReverseThrust（{n} 个，反转比例={REV_THR_FRAC}）")
        if not so.exists():
            log(f"    ⚠️ 找不到 {so}，请先编译："
                f"px4_changes/gz_plugins/airground_revthrust")

    # ⑤ 我们的 joint_state 话题换名，避免和 PX4 抢话题
    text = text.replace('<topic>/joint_state</topic>', '<topic>/airground/joint_state</topic>')
    log("⑤ joint_state 话题改名 → /airground/joint_state")

    # ⑤b 关节状态**降频** 1000 → 50 Hz
    #
    #    ⚠️ 必须降：1000 Hz × ~4 KB 文本 ≈ **4 MB/s**，`gz topic -e` 的文本
    #       格式化跟不上，管道里会积压好几秒 → 上位机拿到的位姿**滞后现实数秒**。
    #       这个延迟在闭环里是致命的：轮式里程计闭环会直接发散（实测原地打转）。
    #       50 Hz 对轮式死推算完全够用（20 Hz 控制循环只需 ≥20 Hz 的反馈）。
    before = text
    text = re.sub(
        r"(<topic>/airground/joint_state</topic>\s*<update_rate>)\d+(</update_rate>)",
        r"\g<1>50\g<2>", text)
    log("⑤b joint_state 降频 1000 → 50 Hz"
        if text != before else "⑤b ⚠️ joint_state 降频未生效（没找到 update_rate）")

    # ⑥ 注入空地机械切换插件 AirGroundMux
    #
    #    ⚠️ 这个插件不是 URDF 里带的，必须由生成器补上，否则：
    #      · 地面模式失效（桨的指令送不到轮子）
    #      · 更隐蔽的是【偏航】：mux 用 prop_zero_offset 决定桨指令的零推力点，
    #        配错了会把桨的差动行程砍掉一半（见文件头 PROP_ZERO 的说明）。
    #    回调函数见 px4_changes/gz_plugins/airground_mux/，
    #    .so 由 px4_changes/install_sim_plugin.sh 编译安装。
    #
    #    ⚠️ 注意：这一段是注入到【URDF】里的，后面要过 `gz sdf -p` 转成 SDF，
    #       而 `gz sdf -p` 会丢掉所有 XML 注释。所以这里写的注释只方便阅读，
    #       最终 model.sdf 里不会出现（部署版里的注释是手工补的）。
    if "airground::AirGroundMux" not in text:
        anchor = "<plugin name='gz::sim::systems::MulticopterMotorModel'"
        if anchor not in text:
            anchor = '<plugin filename="gz-sim-multicopter-motor-model-system"'
        text = text.replace(anchor, mux_plugin_block() + "\n    " + anchor, 1)
        log(f"⑥ 注入 AirGroundMux（prop_zero_offset={PROP_ZERO}，配 REV={REV_FLAG}）")

    return text


# ============================================================ 2. SDF 后处理

def postprocess_sdf(sdf):
    # 模型名
    sdf = re.sub(r"<model name='robot'>", f"<model name='{MODEL_NAME}'>", sdf)
    log(f"SDF 模型名 → {MODEL_NAME}")

    # 给模型根节点加初始位姿（必须！否则机身刷进地面里，见 SPAWN_POSE 注释）
    n_pose = 0
    if SPAWN_POSE:
        sdf, n_pose = re.subn(
            rf"(<model name='{MODEL_NAME}'>)",
            rf"\1\n    <pose>{SPAWN_POSE}</pose>", sdf, count=1)
    log(f"模型初始位姿 = {SPAWN_POSE}   （{n_pose} 处；不给会把机身刷进地面）")

    # 模型级关闭自碰撞
    # URDF 里那些 <gazebo reference="link9"><self_collide>false</self_collide></gazebo>
    # 转成 SDF 后是【link 级】的，而 Gazebo 真正认的是【model 级】开关。
    # 不关的话，摆臂会撞上机身的碰撞体，被卡住无法折叠
    # （症状：0.7 N·m 完全不动、3.0 N·m 能硬顶开）。
    sdf, n_sc = re.subn(
        rf"(<model name='{MODEL_NAME}'>)",
        r"\1\n    <self_collide>false</self_collide>", sdf, count=1)
    log(f"模型级 self_collide=false   （{n_sc} 处）")

    # mesh 路径 → model:// 形式
    n = len(re.findall(r'<uri>meshes/', sdf))
    sdf = re.sub(r'<uri>meshes/', f'<uri>model://{MODEL_NAME}/meshes/', sdf)
    log(f"mesh 路径 → model://{MODEL_NAME}/meshes/  （{n} 处）")

    # 往 base_link 里注入传感器
    m = re.search(r"(<link name='base_link'>)(.*?)(</link>)", sdf, re.S)
    if not m:
        raise RuntimeError("在 SDF 里找不到 <link name='base_link'>！")
    sdf = sdf[:m.end(2)] + SENSORS + sdf[m.end(2):]
    log("base_link 注入 IMU / 磁力计 / 气压计 / GNSS")
    return sdf


# ============================================================ 3. 配置文件

def world_sdf():
    """基于 PX4 的 default.sdf 生成一个【地面摩擦正确】的世界。

    ⚠️⚠️ 为什么必须要这一步（2026-10-12 定性）：
      PX4 的 default.sdf 里地面是
          <friction><ode/></friction>          ← 空的！
      空 ode 表示摩擦系数取 SDF 默认值 = 1.0。
      而 Gazebo 的有效摩擦是两接触面的【几何平均】√(μ_A·μ_B)：

          独立模式 (robot_world.sdf 地面): √(0.4 × 0.4) = 0.40  ← 当初专门配的
          PX4 默认  (default.sdf 地面)   : √(1.0 × 0.4) = 0.63  ← 高了 58%！

      摩擦一大，0.7 N·m 的舵机就拖不动轮子，摆臂折叠被地面剥离阻力卡死。
      这就是"独立模式能折 48°，接上 PX4 却连 1° 都动不了"的真正原因
      （与之前 mu=1.2 把舵机卡死在 1.6° 是同一类问题）。
    """
    src = PX4 / "Tools/simulation/gz/worlds/default.sdf"
    if not src.exists():
        raise RuntimeError(f"找不到 {src}")

    text = src.read_text(encoding="utf-8")
    text = text.replace('<world name="default">',
                        f'<world name="{WORLD_NAME}">', 1)

    # 物理步长：PX4 默认 4 ms(250 Hz)，独立模式 robot_world.sdf 是 1 ms(1000 Hz)。
    if STEP_SIZE:
        text = re.sub(r'<max_step_size>[^<]*</max_step_size>',
                      f'<max_step_size>{STEP_SIZE}</max_step_size>', text, count=1)
        rate = int(round(1.0 / STEP_SIZE))
        text = re.sub(r'<real_time_update_rate>[^<]*</real_time_update_rate>',
                      f'<real_time_update_rate>{rate}</real_time_update_rate>',
                      text, count=1)

    # 重力覆盖：GRAVITY="0 0 0" 让机器人永久悬浮 → 真正的零负载测试
    if GRAVITY:
        text, n_g = re.subn(r'<gravity>[^<]*</gravity>',
                            f'<gravity>{GRAVITY}</gravity>', text, count=1)
        if n_g != 1:
            raise RuntimeError("世界文件的 <gravity> 改写失败")

    def fix_ground(m):
        b = m.group(0)
        if "<ode/>" not in b:
            return b
        return b.replace(
            "<ode/>",
            f"<ode>\n              <mu>{GROUND_MU}</mu>\n"
            f"              <mu2>{GROUND_MU}</mu2>\n            </ode>")

    text, n = re.subn(r'<model name="ground_plane">.*?</model>',
                      fix_ground, text, flags=re.S)
    if n != 1 or f"<mu>{GROUND_MU}</mu>" not in text:
        raise RuntimeError("世界文件的 ground_plane 地面摩擦改写失败")

    return text


def model_config():
    return f"""<?xml version="1.0"?>
<model>
  <name>{MODEL_NAME}</name>
  <version>1.0</version>
  <sdf version="1.10">model.sdf</sdf>
  <author>
    <name>air-ground robot project</name>
    <email>noreply@example.com</email>
  </author>
  <description>
    空-地两栖机器人：4 螺旋桨 + 2 摆臂舵机(servo_0/servo_1) + 4 轮子。
    由 robot.urdf 自动生成，供 PX4 SITL (gz_bridge) 使用。
    整机 679.86 g，推重比 3.0，悬停转速 577 rad/s（PX4 量纲 0~1000）。
  </description>
</model>
"""


def airframe_script():
    """PX4 airframe：控制分配 + 传感器使能 + 舵机"""
    lines = [
        ". ${R}etc/init.d/rc.mc_defaults",
        "",
        "PX4_SIMULATOR=${PX4_SIMULATOR:=gz}",
        f"PX4_GZ_WORLD=${{PX4_GZ_WORLD:={WORLD_NAME}}}",
        f"PX4_SIM_MODEL=${{PX4_SIM_MODEL:={MODEL_NAME}}}",
        "",
        "# ⚠️⚠️ 这里为什么用 param set（强制），而不是 param set-default？ ⚠️⚠️",
        "#",
        "#   param set-default  =「只在参数【还没有值】时才写入」",
        "#   而 PX4 SITL 会把参数【持久化】到 build/px4_sitl_default/rootfs/parameters.bson",
        "#   → 只要 bson 里已经有这个参数（比如某次调试时运行时改过），",
        "#     airframe 里的 set-default 就【永远不再生效】，表现为",
        "#     “代码明明改了，跑起来却没变化”（踩过两次）。",
        "#",
        "#   所以：【机体接口类】参数一律用 param set 强制覆盖，保证每次启动都是对的。",
        "#         【性能调参类】（如 MPC_THR_HOVER）保留 set-default，允许用户覆盖微调。",
        "",
        "# ==================== 接口使能 ====================",
        "param set SIM_GZ_EN 1",
        "",
        "# ==================== 多旋翼控制分配 ====================",
        "param set CA_AIRFRAME 0",
        "param set CA_ROTOR_COUNT 4",
        "",
    ]
    # 桨位置（相对重心，从 URDF 用前向运动学算出）
    #
    # ⚠️⚠️ 符号陷阱（踩过）⚠️⚠️
    #   URDF/Gazebo 用 REP-103：x 前、y **左**、z 上
    #   PX4 用 NED/FRD     ：x 前、y **右**、z 下
    #   joint3/5 在 URDF 里 y = -0.1100（Gazebo 的"右侧"），
    #   换算到 PX4 系是 y = **+0.1100**。
    #   如果直接把 URDF 的 y 抄进 CA_ROTORx_PY，PX4 会以为桨在左边 →
    #   整个左右镜像 → **横滚环变正反馈** → 一起飞就翻覆（实测 481°/s）。
    #   所以这里必须把 y 取反。
    #   （x 两个坐标系同向，不用动；这也正是"俯仰正常、横滚翻车"的原因）
    pos = [(0.1008, +0.1100), (0.1008, -0.1100),
           (-0.1092, +0.1100), (-0.1092, -0.1100)]
    # KM 符号：取反 y 之后，桨0/桨3 自然落在对角线上共用同号 —— 正是 PX4 官方 quad-X 布局
    # （KM 由桨的真实旋转方向决定，与 y 取反无关，故保持原样）
    km_sign = [+1, -1, -1, +1]
    for i, (jn, ln, tag, idx) in enumerate(ROTORS):
        px, py = pos[idx]
        lines += [
            f"# 桨{idx} {tag} ({jn} -> {ln})",
            f"param set CA_ROTOR{idx}_PX {px:+.4f}",
            f"param set CA_ROTOR{idx}_PY {py:+.4f}",
            f"param set CA_ROTOR{idx}_KM {km_sign[idx] * 0.05:+.2f}",
            "",
        ]
    lines += [
        "# ==================== 桨通道：单向推力 ====================",
        "# ⚠️ 必须显式写死（不能用默认值）：PX4 SITL 会把参数持久化到",
        "#    build/px4_sitl_default/rootfs/parameters.bson。若之前调试时留过",
        "#    CA_R_REV=15，这里不强制覆盖就会沿用旧值，表现为偏航异常。",
        "#",
        "#    CA_R_REV 是【通道级】双向标志，桨和轮共用 CA_ROTOR0..3：",
        "#      · 轮只有地面模式才需要双向（由 AirGroundMux 用 zero_offset=500 解码）",
        "#      · 桨只需要单向 0..1 推力，零推力点在 0",
        "#    所以飞行侧固定 REV=0 + DIS=0；轮的换向交给 mux 自己处理。",
        "#",
        f"# 当前取值：CA_R_REV={REV_FLAG}  EC_DIS={EC_DIS}"
        f"（由环境变量 CA_R_REV / EC_DIS 控制）",
        f"param set CA_R_REV {REV_FLAG}",
        f"param set SIM_GZ_EC_DIS1 {EC_DIS}",
        f"param set SIM_GZ_EC_DIS2 {EC_DIS}",
        f"param set SIM_GZ_EC_DIS3 {EC_DIS}",
        f"param set SIM_GZ_EC_DIS4 {EC_DIS}",
        "",
        "# ==================== 传感器使能 ====================",
        "param set SENS_EN_MAGSIM 0",
        "",
        "# ==================== 仿真环境配置（解锁必需）====================",
        "# 实测教训：不加这两行，ARM 命令虽然回 ACCEPTED，",
        "#           但 HEARTBEAT 的解锁位始终是 False —— 飞机根本没解锁。",
        "#           后果极其隐蔽：gz_bridge 里 _armed.armed=false → 所有输出取",
        "#           DIS 值 → 舵机永远停在 DIS 位，看起来像【机构卡死】。",
        "#",
        "# 根因在 commander 的 modeCheck：",
        "#   if (manual_control_signal_lost && mode_req_manual_control != 0) {",
        "#       ... reporter.clearArmingBits(mode_req_manual_control);   # 无条件执行",
        "#   }",
        "# 开机默认 Position 模式【需要摇杆】，仿真里既无遥控器也没摇杆",
        "# → 该模式被 clearArmingBits 移出可解锁集合 → 解锁被拒。",
        "#",
        "# COM_RC_IN_MODE=1 = MAVLink only，禁用 RC 及相关解锁前检查。",
        "# QGC 的虚拟摇杆走 MANUAL_CONTROL（就是 MAVLink），所以这个值不冲突。",
        "param set COM_RC_IN_MODE 1",
        "",
        "# 数据链丢失保护：纯仿真无真实数传链路，关掉（默认即 0，显式写出防污染）",
        "param set NAV_DLL_ACT 0",
        "",
        "# ==================== 悬停油门（性能调参类，保留 set-default）====================",
        "# PX4 默认 MPC_THR_HOVER=0.5，但我们的实际悬停油门是 1/sqrt(TWR)。",
        "# TWR=3 时 = 1/sqrt(3) = 0.577。不设的话 PX4 会以为 50% 就该悬停，",
        "# 结果起飞油门爬到 575 就停住，机器人抬不起来。",
        f"param set-default MPC_THR_HOVER {1.0 / math.sqrt(TWR):.4f}",
        "",
        "# ==================== ESC / 舵机 功能映射 ====================",
        "# 电机输出 1~4 → Gazebo 侧 4 个 MulticopterMotorModel",
        "param set SIM_GZ_EC_FUNC1 101",
        "param set SIM_GZ_EC_FUNC2 102",
        "param set SIM_GZ_EC_FUNC3 103",
        "param set SIM_GZ_EC_FUNC4 104",
        "",
        "# ==================== 9 路摆臂角 / 10 路模式切换 ====================",
        "# 功能编号（来自 PX4 的 output_functions.yaml）：",
        "#   201~215 = Servo 1~15      ← 由 uORB actuator_servos 驱动（多旋翼下是 NaN）",
        "#   301~306 = Peripheral_via_Actuator_Set 1~6 ← 由 MAV_CMD_DO_SET_ACTUATOR 驱动 ✅",
        "#   407~412 = RC_AUX1~6       ← 由 manual_control_setpoint.aux1~6 驱动",
        "# 默认选 301：可直接用 DO_SET_ACTUATOR 控制，简单且可脚本化。",
        "# 用 SERVO_SRC=aux1 可改成 407，让舵机跟随一个连续通道（滑条/手柄）。",
        f"param set SIM_GZ_SV_FUNC1 {SERVO_FUNC}",
        "#",
        "#   9 路（servo_0）= 摆臂角；10 路（servo_1）= 飞行/地面模式切换。",
        "#   实机两个舵机完全解耦：1 号管摆臂角（0.7 N·m + 20:1 蜗轮蜗杆），",
        "#   2 号管模式切换（45° = 空中，135° = 地面）。",
        "#   仿真里 servo_0 / servo_1 两个摆臂关节仍共用 /servo_0，只复现摆臂角。",
        "param set SIM_GZ_SV_FUNC2 302",
        "",
        "# 输入值域：注意！SIM_GZ_SV_MIN/MAX/DIS/FAIL 是【0~1000 的整数】，不是 [-1,1]！",
        "#   源码 module.yaml 的 standard_params 定义：",
        "#       disarmed {min:0, max:1000, default:500}",
        "#       min      {min:0, max:1000, default:0}",
        "#       max      {min:0, max:1000, default:1000}",
        "#       failsafe {min:0, max:1000}",
        "#   mixer_module.cpp 的 updateParams() 用 param_get(..., &int32_t) 读取，",
        "#   越界（比如写 -1）会被拒 → 回落成上面那个 default。",
        "#",
        "# 两层映射（务必分清）：",
        "#   第 1 层  mixer_module（-> outputs[i]，范围 [0,1000]）：",
        "#       收到 DO_SET_ACTUATOR:  outputs = interpolate(param1, -1,1,  MIN1, MAX1)",
        "#       没收到命令（NAN）  :  outputs = DIS1",
        "#   第 2 层  GZMixingInterfaceServo（-> 关节角度）：",
        "#       angle = MINA1 + (MAXA1-MINA1) * (outputs - MIN1) / (MAX1 - MIN1)",
        "#",
        "# 所以取 MIN1=0 / MAX1=1000，第 1 层就是恒等变换，查表最直观：",
        "#       param1 = -1  ->  outputs=0    -> angle = 0°",
        "#       param1 =  0  ->  outputs=500  -> angle = 26°",
        "#       param1 = +1  ->  outputs=1000 -> angle = 52°",
        "param set SIM_GZ_SV_MIN1  0",
        "param set SIM_GZ_SV_MAX1  1000",
        "",
        "# 角度范围（度）—— 对应 URDF 里摆臂的 0 ~ 0.9076 rad",
        "param set SIM_GZ_SV_MINA1 0",
        "param set SIM_GZ_SV_MAXA1 52",
        "",
        "# 未解锁 → outputs = DIS1 = 0 → angle = MINA1 = 0°（摆臂水平 = 飞行安全位）",
        "# 失效保护 → 同上，也停在 0°",
        "param set SIM_GZ_SV_DIS1  0",
        "param set SIM_GZ_SV_FAIL1 0",
        "",
        "# ── 10 路模式切换：45° = 空中，135° = 地面 ──",
        "#   DO_SET_ACTUATOR(187) param2 = -1 → 45°；+1 → 135°",
        "param set SIM_GZ_SV_MIN2  0",
        "param set SIM_GZ_SV_MAX2  1000",
        "param set SIM_GZ_SV_MINA2 45",
        "param set SIM_GZ_SV_MAXA2 135",
        "param set SIM_GZ_SV_DIS2  0",
        "param set SIM_GZ_SV_FAIL2 0",
        "",
        "# ==================== 地面驱动模块 ====================",
        "# GROUND_DRIVE 外部模式：摆臂摆到 52° 后从 QGC / `commander mode extN` 切进去，",
        "# 该模块独占 actuator_motors（飞行模式下常驻但不写电机，arming check 也不干扰）。",
        "# ⚠️ 若模块没编译进去（CONFIG_MODULES_GROUND_DRIVE=n），",
        "#    这一行只会打印 unknown command，不影响其它启动流程。",
        "ground_drive start",
    ]
    return "\n".join(lines) + "\n"


# ============================================================ main

def main():
    if not SRC_URDF.exists():
        sys.exit(f"找不到 {SRC_URDF}")

    print("=" * 68)
    print(f"生成 PX4 模型: {MODEL_NAME}   (实例名 {INSTANCE})")
    print("=" * 68)

    print("\n[1/5] 改造 URDF")
    tmp_urdf = HERE / "_px4_tmp.urdf"
    tmp_urdf.write_text(transform_urdf(SRC_URDF.read_text()))

    print("\n[2/5] 转成 SDF（gz sdf -p）")
    r = subprocess.run(["gz", "sdf", "-p", str(tmp_urdf)],
                       capture_output=True, text=True, cwd=str(HERE))
    if r.returncode != 0 or not r.stdout.strip():
        tmp_urdf.unlink(missing_ok=True)
        sys.exit(f"转换失败:\n{r.stderr[:800]}")
    log(f"转换成功，SDF {len(r.stdout)} 字节")
    tmp_urdf.unlink(missing_ok=True)

    print("\n[3/5] 后处理 SDF")
    sdf = postprocess_sdf(r.stdout)

    print("\n[4/5] 写入模型目录 + 仿真世界")
    MODEL_DIR.mkdir(parents=True, exist_ok=True)
    (MODEL_DIR / "model.sdf").write_text(sdf)
    log(f"model.sdf        ({len(sdf)} 字节)")
    (MODEL_DIR / "model.config").write_text(model_config())
    log("model.config")

    dst_meshes = MODEL_DIR / "meshes"
    if SRC_MESHES.is_dir():
        if dst_meshes.exists():
            shutil.rmtree(dst_meshes)
        shutil.copytree(SRC_MESHES, dst_meshes)
        log(f"meshes/          ({len(list(dst_meshes.iterdir()))} 个文件)")
    else:
        log("⚠ 源 meshes 目录不存在，跳过")

    # 世界文件：地面摩擦必须与轮子的 mu1/mu2 配套（详见 world_sdf 注释）
    WORLD_OUT.parent.mkdir(parents=True, exist_ok=True)
    WORLD_OUT.write_text(world_sdf(), encoding="utf-8")
    log(f"world            {WORLD_OUT.name}  （地面 mu={GROUND_MU}）")

    print("\n[5/5] 写 airframe")
    AIRFRAME.write_text(airframe_script())
    log(f"{AIRFRAME.name}")

    # ---- 校验 ----
    print("\n" + "=" * 68)
    print("校验")
    print("=" * 68)
    r = subprocess.run(["gz", "sdf", "-p", str(MODEL_DIR / "model.sdf")],
                       capture_output=True, text=True)
    print(f"  model.sdf 语法: {'✅ OK' if r.returncode == 0 else '❌ 失败'}")
    if r.returncode != 0:
        print(r.stderr[:600])

    t = (MODEL_DIR / "model.sdf").read_text()
    checks = [
        ("根 link 名 = base_link", "<link name='base_link'>" in t),
        ("舵机关节 servo_0/1", "'servo_0'" in t and "'servo_1'" in t),
        ("IMU 传感器名正确", 'name="imu_sensor"' in t),
        ("磁力计名正确", 'name="magnetometer_sensor"' in t),
        ("电机话题 = command/motor_speed", "<commandSubTopic>command/motor_speed</commandSubTopic>" in t),
        ("已移除 robotNamespace", "robotNamespace" not in t),
        ("maxRotVelocity = 1000", f"<maxRotVelocity>{MAX_ROT}</maxRotVelocity>" in t),
        ("mesh 路径 = model://", f"model://{MODEL_NAME}/meshes/" in t),
    ]
    for name, ok in checks:
        print(f"  {'✅' if ok else '❌'} {name}")

    print(f"\n产出：{MODEL_DIR}")
    print(f"      {AIRFRAME}")
    print("\n下一步：")
    print("  cd /home/yuan/PX4-Autopilot && "
          "PX4_GZ_HEADLESS=1 make px4_sitl gz_airground")


if __name__ == "__main__":
    main()
