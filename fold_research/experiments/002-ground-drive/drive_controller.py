#!/usr/bin/env python3
"""
drive_controller.py —— 地面「开到 (x, y, ψ)」纯跟踪闭环（库 + 自测 CLI）

定位
----
P1 收尾交付物。把 001/002 里的一次性脚本流程收敛成一个**可被上层编排复用**的
模块：

    from drive_controller import DriveController, enter_ground_mode
    dc = DriveController()
    enter_ground_mode(dc.backend)
    r = dc.drive_to(n=5.0, e=0.0, psi=math.pi / 2)
    print(r.err_gz, r.arrived)

直接服务 P2（地面导航闭环）与 P3（空地统一状态机）。

────────────────────────────────────────────────────────────────────
一、坐标系（先看这段，本项目在这上面翻过两次车）
────────────────────────────────────────────────────────────────────
* 对外**一律用 NED**（与 PX4 一致）：
      n = 北，e = 东，ψ = 航向，**0 = 正北，顺时针为正**
* Gazebo 真值是 **ENU**：north = enu_y，east = enu_x，ψ_ned = π/2 − ψ_enu
* MAVLink `yawspeed` 正 = 顺时针 = NED ψ 增大 —— **同向，不用取反**
  （002 实测：yawspeed +0.4 → ENU 航向减小 0.170 = 顺时针，符号自洽）
* ⚠️ `MANUAL_CONTROL` 的 `z`（油门）中位是 **500**，`x/y/r` 中位才是 0。
  本文件用 `SET_POSITION_TARGET_LOCAL_NED`，不走那条坑。

────────────────────────────────────────────────────────────────────
二、标定系数（来自 experiments/002-ground-drive/ground_calib.py 实测）
────────────────────────────────────────────────────────────────────
  转向增益 SKID
      指令 ω → 实际 ω 的比值：**0.425（正转）/ 0.365（反转）**
      方向正确，但轮子靠横向刮擦转向（"打滑"）。要让车真的转 ω_des，
      指令必须 ×1/SKID → **前馈放大 2.35 / 2.74 倍**（文档写的 ×2.53 是均值）。
      正反向差 15%，所以代码里**按符号分别取**，顺手把遗留问题 #2 也补偿掉。

  速度增益 V_GAIN
      指令 0.30 m/s → 真值 0.271（−9.5%）。根因**不是控制器**：模块 `ATDBG`
      显示 `v_sp=0.300 / v_meas=0.29` 闭环已收敛，是 EKF 地面速度偏高 ~8%。
      该偏差随后被 `imu_sensor` 陀螺底噪 0.00087→0.025（消灭 land detector 的
      假 ZUPT）压到 **1.9%**，故**默认 V_GAIN = 1.00**；若换回旧模型又测到
      −9.5%，`--v-gain 0.905` 打开补偿即可。

  里程计系数（本文件不用，留给 P2 的里程计位姿源）
      ODOM_SCALE 0.994（轮速→真速度，轮子几乎不打滑）
      ODOM_SKID  0.521（轮速差→真偏航率）

────────────────────────────────────────────────────────────────────
三、为什么纯跟踪能"吸收"标定误差
────────────────────────────────────────────────────────────────────
终点的判据是**位置**不是速度。速度增益差 10% 只让全程慢 10%（时间变长），
终点误差不受影响。所以真正必须补偿的只有**转向增益**：它会让车"转不到位"，
而航向闭环又反过来把车带偏。SKID 前馈 + 航向 P 闭环一起解决这件事。

────────────────────────────────────────────────────────────────────
用法
────────────────────────────────────────────────────────────────────
  # ① 离线自测（纯 python 运动学，**不用起仿真**，2 秒出结果）
  python3 drive_controller.py --offline

  # ② 实机/仿真：开 5 m 到点（P1 验收条件：误差 < 0.3 m）
  GZ_PARTITION=fold python3 drive_controller.py --to 5,0

  # ③ 开过去再转 90° 朝东
  GZ_PARTITION=fold python3 drive_controller.py --to 5,0 --psi 90

  # ④ 连跑航点（P2 预演）
  GZ_PARTITION=fold python3 drive_controller.py --route "2,0;2,2;0,2;0,0"
"""

import argparse
import fcntl
import json
import math
import os
import re
import socket
import subprocess
import sys
import time

import numpy as np

from pymavlink.dialects.v20 import common as mav_common

# ====================================================================
# 标定系数（实测，别凭直觉改）
# ====================================================================
# ⚠️ 模块的 yaw_rate → 实际偏航率**不是线性的，是饱和型**。实测（`yaw_probe.py`，
#    已修掉订阅滞后之后）：
#        yaw_cmd 0.40 → 实际 0.204 rad/s → 增益 0.51
#        yaw_cmd 0.98 → 实际 0.389 rad/s → 增益 0.40
#    闭环常用区间在 0.3~0.6 rad/s，取中间值 0.45。反正在位姿闭环里，10% 的增益
#    误差会被位置环吸收；真正致命的是延迟（已修，见 `_read()` 的注释）。
SKID_POS = 0.45         # 指令 ω>0（顺时针）时的实际/指令比
SKID_NEG = 0.45         # 指令 ω<0（逆时针）时的实际/指令比
V_GAIN = 1.00           # 实际/指令 速度比（陀螺底噪修复后 ≈1.0；旧模型 0.905）
ODOM_SCALE = 0.994      # 轮速 → 真速度
ODOM_SKID = 0.521       # 轮速差 → 真偏航率（轮子靠横向刮擦转向，滚动量偏大）
WHEEL_R = 0.040         # 轮半径 m（AT_WHEEL_R）
WHEEL_TRACK = 0.165     # 轮距 m（AT_WHEEL_TRACK）

# ====================================================================
# 控制参数
# ====================================================================
V_CRUISE = 0.50         # 巡航速度 m/s（实测 0.3~0.6 都稳）
V_MIN = 0.08            # 打舵降速后的下限，避免原地蹭
V_CMD_MAX = 1.20        # 发出去的速度上限（模块内部亦有 cmd_max）
W_TRUE_MAX = 0.60       # **实际**偏航率上限 rad/s
YAW_CMD_MAX = 2.00      # 发出去的 yawspeed 上限（×2.53 之后的值）
K_HEADING = 1.60        # 原地转向 / 末端对准的 P 增益 1/s
LD_K = 0.65             # 前视距离 = LD_K · v  (s)
LD_MIN = 0.30           # 前视距离下限 m
SLOW_R = 0.60           # 距终点小于该值线性降速 m
ARRIVE_R = 0.12         # 到位判定半径 m
TURN_FIRST = 0.90       # |α| > 该值（52°）时先原地转再走 rad
PSI_TOL = math.radians(8.0)   # 航向到位容差

# ====================================================================
# 通讯
# ====================================================================
PORT = 18570            # PX4 端 GCS UDP
LOCAL = 14562           # 本脚本独立端口（14555=002, 14557=004, 避开 QGC 14550）
PARTITION = os.environ.get("GZ_PARTITION", "fold")

PX4_CUSTOM_MAIN_AUTO = 4
PX4_CUSTOM_SUB_EXTERNAL1 = 11

# type_mask = 1991 = 0b0000111110000111
#   忽略 position(1+2+4) / accel(64+128+256) / force(512) / yaw(1024)
#   使用 velocity + yaw_rate
TYPE_MASK_VEL_YAW = 1991


def wrap_pi(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


def gz_env():
    return dict(os.environ, GZ_PARTITION=PARTITION)


def gz_pose_enu(world: str | None = None):
    """Gazebo 真值位姿（ENU）：→ (x_east, y_north, z_up, yaw_enu) 或 None

    只在每段开始/结束时调用（起一个子进程约 80 ms），不进闭环。

    `world` 为世界名（默认取环境变量 `GZ_WORLD`，再默认 `airground`）。
    ⚠️ 2026-12-05 修：原来话题写死 `/world/airground/pose/info`，
       在 `airground_obstacles` 下**静默返回 None** —— 所有依赖它的
       "真值对比"都变成了空值，却没报错。
    """
    world = world or os.environ.get("GZ_WORLD", "airground")
    try:
        out = subprocess.run(
            ["gz", "topic", "-e", "-t", f"/world/{world}/pose/info", "-n", "1"],
            capture_output=True, text=True, timeout=15, env=gz_env()).stdout
    except Exception:
        return None
    for blk in out.split("pose {")[1:]:
        m = re.search(r'name:\s*"([^"]+)"', blk)
        if not (m and m.group(1).startswith("airground")):
            continue
        p = re.search(r"position\s*\{(.*?)\}", blk, re.S)
        q = re.search(r"orientation\s*\{(.*?)\}", blk, re.S)
        if not p or not q:
            continue

        def g(block, k):
            mm = re.search(rf"{k}:\s*(-?[\d.eE+\-]+)", block)
            return float(mm.group(1)) if mm else float("nan")

        qx, qy, qz, qw = (g(q.group(1), k) for k in ("x", "y", "z", "w"))
        yaw_enu = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        return (g(p.group(1), "x"), g(p.group(1), "y"), g(p.group(1), "z"), yaw_enu)
    return None


def enu_to_ned(pose_enu):
    """→ (n, e, psi_ned)"""
    x_e, y_n, _z, yaw_e = pose_enu
    return (y_n, x_e, wrap_pi(math.pi / 2 - yaw_e))


class MavBackend:
    """MAVLink 后端：NED 位姿读 + (v_body, yawspeed) 写

    `pose()` → (n, e, psi_ned)；`send()` 只负责把**已经标定换算过**的指令发出去。

    空中阶段（P3 空地统一任务）另外用两个口子：
        `set_vel_ned(vn, ve, vd, yaw_rate)`  —— 世界系速度 + 偏航率（offboard）
        `mc_fwd`                              —— 非 None 时每拍补一条 MANUAL_CONTROL
    """

    def __init__(self, port=PORT, local=LOCAL):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.s.bind(("127.0.0.1", local))
        self.s.setblocking(False)
        self.mav = mav_common.MAVLink(None, srcSystem=255, srcComponent=0)
        self.mav.robust_parsing = True
        self.port = port
        self.t0 = time.time()
        self.armed = None
        self.custom_mode = None
        self.n = self.e = self.d = float("nan")
        self.vn = self.ve = float("nan")
        self.psi = 0.0
        self._last_cmd = (0.0, 0.0)
        # 非 None 时每拍补一条 MANUAL_CONTROL（x = mc_fwd）
        # ⚠️ z 必须发 500（中位），发 0 等于油门全收 → 车会倒着开
        self.mc_fwd = None
        # 非 0 时同一帧带上 aux2（GD_MODE_AUX 默认 2，+1=地面档/-1=空中档）
        # ⚠️ 不带它的话 ground_drive 的 updateModeSwitch() 会因
        #    |aux| < 0.2 直接 return，模式永远进不了 ground，
        #    于是 driveWheels() 的门控把轮子锁死（实测纹丝不动）。
        self.mc_aux2 = 0.0
        # 转向摇杆 [-1,1] → MAVLink y(roll) → 模块 w_cmd = GD_YAW_GAIN × roll
        self.mc_steer = 0.0

    # ---------------- 底层 ----------------
    def send_msg(self, m):
        try:
            self.s.sendto(m.pack(self.mav), ("127.0.0.1", self.port))
        except OSError:
            pass

    def heartbeat(self):
        self.send_msg(mav_common.MAVLink_heartbeat_message(6, 8, 0, 0, 0, 3))

    def cmd(self, c, p1=0.0, p2=0.0, p3=0.0, p4=0.0, p5=0.0, p6=0.0, p7=0.0):
        self.send_msg(mav_common.MAVLink_command_long_message(
            1, 1, c, 0, p1, p2, p3, p4, p5, p6, p7))

    def set_msg_interval(self, msg_id, hz):
        """CMDL 511：把某条消息流调到 hz（0 = 恢复默认）"""
        self.cmd(511, msg_id, int(1e6 / hz) if hz > 0 else -1)

    def set_param(self, name: str, value: float):
        """PARAM_SET（FLOAT）。用于运行时改 ground_drive 模块的参数。"""
        self.send_msg(mav_common.MAVLink_param_set_message(
            1, 1, name.encode()[:16], float(value),
            mav_common.MAV_PARAM_TYPE_REAL32))

    def drain(self):
        while True:
            try:
                data, _ = self.s.recvfrom(65535)
            except (BlockingIOError, OSError):
                return
            for m in self.mav.parse_buffer(data) or []:
                t = m.get_type()
                if t == "HEARTBEAT" and m.get_srcSystem() != 255:
                    self.armed = bool(m.base_mode & 128)
                    self.custom_mode = m.custom_mode
                elif t == "LOCAL_POSITION_NED":
                    self.n, self.e, self.d = m.x, m.y, m.z
                    self.vn, self.ve = m.vx, m.vy
                elif t == "ATTITUDE":
                    self.psi = m.yaw

    # ---------------- 接口 ----------------
    def pose(self):
        return (self.n, self.e, self.psi)

    def poll(self):
        """闭环每拍必须调用：发心跳 + 收消息

        ⚠️ 漏掉它就两个后果同时发生：① PX4 判定 GCS 掉线（不给发心跳）；
           ② 本地 `n/e/psi` 永远停在初值（没人 drain）——表现为“车一动不动、
           误差等于全程距离”。实现完之后实测就是踩了这个。
        """
        self.heartbeat()
        if self.mc_fwd is not None:
            # 模块的 driveWheels() 只认 manual_control_setpoint；接地瞬间没摇杆
            # 输入会把轮子锁死（把 0.5 m/s 直接刹掉 25%）。
            #
            # ⚠️ 必须同时带 aux2：ground_drive::updateModeSwitch() 靠
            #    getAux(mcs, GD_MODE_AUX=2) 切空/地模式，|aux| < 0.2 直接
            #    return。2026-12-04 实测：pitch=0.3、valid=True 都正常，
            #    但 aux2 为 0 → 模式没切 → 轮子纹丝不动（0.021 m/2 s）。
            # MAVLink_manual_control 的参数顺序（pymavlink v20）：
            #   target,x,y,z,r,buttons,buttons2,enabled_extensions,s,t,aux1..aux6
            # enabled_extensions 位：bit0=s, bit1=t, bit2=aux1, bit3=aux2 ...
            ext = (1 << 3) if self.mc_aux2 else 0
            aux2 = int(clamp(self.mc_aux2, -1.0, 1.0) * 1000)
            self.send_msg(mav_common.MAVLink_manual_control_message(
                1,
                # x = pitch（先补死区再乘构型符号，见 MC_FWD_SIGN）
                int(clamp(MC_FWD_SIGN * dz_compensate(self.mc_fwd),
                          -1.0, 1.0) * 1000),
                # y = roll（转向）；小信号不补死区就会被模块直接归零
                # ✅ 不取反：实测 w=+0.675 时 psi 减小（逆时针），而
                #    DriveController 约定 w>0 = 顺时针（psi 增大）——一致。
                #    2026-12-05 A/B 在摆臂 0° 与 34° 下都复现了这个符号。
                int(clamp(dz_compensate(self.mc_steer), -1.0, 1.0) * 1000),
                500, 0, 0,
                0, ext, 0, 0, 0, aux2, 0, 0, 0, 0))
        self.drain()

    def set_vel_ned(self, vn, ve, vd, yaw_rate=0.0):
        """世界系（NED）速度 + 偏航率 —— 空中 offboard 用

        type_mask = 7|1024 = 1031：忽略 position(1+2+4) 与 yaw(1024)，
        **yaw_rate 生效**。注意不能用 7|2048（那是忽略 yaw_rate）。
        """
        boot_ms = int((time.time() - self.t0) * 1000) % (2 ** 32)
        self.send_msg(mav_common.MAVLink_set_position_target_local_ned_message(
            boot_ms, 1, 1, mav_common.MAV_FRAME_LOCAL_NED, 1031,
            0.0, 0.0, 0.0, vn, ve, vd, 0.0, 0.0, 0.0, 0.0, yaw_rate))

    def send(self, v_body, yaw_rate_cmd):
        """v_body 沿**当前 NED 航向**；yaw_rate_cmd 单位 rad/s（正=顺时针）"""
        self._last_cmd = (v_body, yaw_rate_cmd)
        boot_ms = int((time.time() - self.t0) * 1000) % (2 ** 32)
        vn = v_body * math.cos(self.psi)
        ve = v_body * math.sin(self.psi)
        self.send_msg(mav_common.MAVLink_set_position_target_local_ned_message(
            boot_ms, 1, 1, mav_common.MAV_FRAME_LOCAL_NED, TYPE_MASK_VEL_YAW,
            0.0, 0.0, 0.0, vn, ve, 0.0, 0.0, 0.0, 0.0, 0.0, yaw_rate_cmd))

    def pump(self, secs):
        """保持链路 secs 秒（含 `mc_fwd`）。

        ⚠️ 内部必须走 `poll()`。早期版本这里是「heartbeat + drain」的独立实现，
        和 `poll()` 重复但少了 `mc_fwd` 那一段 —— 结果是设了 `mav.mc_fwd = 0.3`
        再调 `pump()`，**一条 MANUAL_CONTROL 都没发出去**，切进 AUTO.EXTERNAL1
        后机器人纹丝不动。
        实测（2026-12-04，007 land）：地面行驶 0.021 m，要求 >0.3 m。
        """
        t_end = time.time() + secs
        while time.time() < t_end:
            self.poll()
            time.sleep(0.02)

    def wait_ready(self, timeout=40.0):
        t = time.time()
        while time.time() - t < timeout:
            self.pump(0.2)
            if abs(self.d) < 1.0 and self.armed is not None:
                return True
        return False


class SimBackend:
    """离线后端：一阶惯性 + 打滑增益，用来验证控制律本身（不连仿真）

    模型刻意把「标定系数」放在**被控对象**里，而不是控制器里：
        actual_v = V_GAIN · v_cmd         （速度指令的兑现率）
        actual_w = SKID_± · yaw_cmd       （差速转向的打滑）
    这样 `--offline` 才能真的检验「前馈补偿有没有把打滑补回来」。
    """

    def __init__(self, n=0.0, e=0.0, psi=0.0, dt=0.05, v_gain=V_GAIN,
                 skid_pos=SKID_POS, skid_neg=SKID_NEG,
                 tau_v=0.25, tau_w=0.20):
        self.n, self.e, self.psi = n, e, psi
        self.v = self.w = 0.0
        self.on_tick = None
        self.dt = dt
        self.v_gain, self.skid_pos, self.skid_neg = v_gain, skid_pos, skid_neg
        self.tau_v, self.tau_w = tau_v, tau_w

    def pose(self):
        return (self.n, self.e, self.psi)

    def poll(self):
        pass            # 离线后端自己推进，不需要心跳

    def send(self, v_body, yaw_rate_cmd):
        # 被控对象兑现指令（含打滑）
        v_tgt = self.v_gain * v_body
        w_tgt = (self.skid_pos if yaw_rate_cmd >= 0 else self.skid_neg) * yaw_rate_cmd
        # 一阶惯性
        self.v += (v_tgt - self.v) * min(1.0, self.dt / self.tau_v)
        self.w += (w_tgt - self.w) * min(1.0, self.dt / self.tau_w)
        # 积分
        self.psi = wrap_pi(self.psi + self.w * self.dt)
        self.n += self.v * math.cos(self.psi) * self.dt
        self.e += self.v * math.sin(self.psi) * self.dt

    def pump(self, secs):
        # 离线时没有外部时钟推进，send() 内已积分；这里只做空等
        time.sleep(0.0)


class OdometryBackend:
    """轮式里程计位姿源：把 `/airground/joint_state` 的四个轮速积分成 (n, e, ψ)

    为什么要它（P2「位姿源对比」）
    ------------------------------
    EKF 在地面依赖 GPS/气压/加速度计，室内或贴地时并不总是可靠；轮式里程计是
    一路**完全独立**的短时位姿源。这个后端就是为了能让 `DriveController` 用
    里程计而不是 EKF 做闭环，从而对比两者在同样轨迹上的漂移。

    积分约定（与 ground_calib.py 一致，那里的系数就是这么量出来的）
    ------------------------------------------------------------
    在 **ENU** 里积分，读出时再转 NED：
        v_body = ½(v_right + v_left)                  × ODOM_SCALE
        ω_enu  = (v_right − v_left) / WHEEL_TRACK     × ODOM_SKID
        x += v·cos(ψ),  y += v·sin(ψ),  ψ += ω·dt

    ⚠️ 左右别凭直觉分：URDF 是 FLU（+y = 左），`servo_0` 的 pose y = −0.0275
       → 子链 link9 在**右**、link10 在**左**；且 joint7/9 轴是 `0 0 −1`、
       joint8/10 是 `0 0 +1`（镜像）。实测：link9 后退 + link10 前进 → ENU 航向
       减小（右转），所以 `(v9−v10)` 与 ENU 偏航率同号。

    ⚠️ 里程计是**死推算**：必须有种子（起始位姿），误差随时间累积。
       本类用 `set_seed()` 从 EKF/真值取一次起点，之后只靠轮速。
    """

    def __init__(self, mav=None, seed=None, scale=ODOM_SCALE, skid=ODOM_SKID,
                 topic="/airground/joint_state", wheel_r=WHEEL_R,
                 track=WHEEL_TRACK,
                 sides=(("joint7", "joint9"), ("joint8", "joint10")),
                 quiet=False):
        self.mav = mav or MavBackend()
        self.scale = scale
        self.skid = skid
        self.wheel_r = wheel_r
        self.track = track
        self.sides = sides                 # (右, 左)
        self.quiet = quiet
        self.enu = [0.0, 0.0, 0.0]
        self.t_last = None
        self.n_samples = 0
        self.n_jump = 0
        self.dist = 0.0                    # 累计路程（估计值）
        if seed is not None:
            self.set_seed(*seed)

        self._buf = b""
        self._proc = subprocess.Popen(
            ["stdbuf", "-oL", "gz", "topic", "-e", "-t", topic],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0,
            env=gz_env())
        fd = self._proc.stdout.fileno()
        fl = fcntl.fcntl(fd, fcntl.F_GETFL)
        fcntl.fcntl(fd, fcntl.F_SETFL, fl | os.O_NONBLOCK)

    # ---------------- 种子 ----------------
    def set_seed(self, n, e, psi_ned):
        """用外部位姿（EKF 或真值）给一次起点，NED 输入"""
        self.enu = [e, n, wrap_pi(math.pi / 2 - psi_ned)]

    # ---------------- 接口 ----------------
    def pose(self):
        x, y, psi = self.enu
        return (y, x, wrap_pi(math.pi / 2 - psi))

    def send(self, v_body, yaw_rate_cmd):
        self.mav.send(v_body, yaw_rate_cmd)

    def poll(self):
        self.mav.poll()                    # 心跳 + 收 MAVLink
        self._read()
        # 外部采样钩子（2026-12-06）：drive_to/follow 是阻塞的，
        # 上层主循环在轮行阶段拿不到控制权，折展角/接触/桨端都会断档。
        # 这里是最自然的采样点 —— 所有输入都在此行之前更新完毕。
        if getattr(self, "on_tick", None) is not None:
            self.on_tick()

    def pump(self, secs):
        """⺏ 必须自己实现：否则 `__getattr__` 会把它转发给 `mav.pump`，
        而那个循环只心跳+drain，**永远不读关节** → `n_samples` 恒为 0
        （踩过：表现为“退回 EKF”）。"""
        t_end = time.time() + secs
        while time.time() < t_end:
            self.poll()
            time.sleep(0.02)

    def close(self):
        try:
            self._proc.terminate()
            time.sleep(0.2)
            self._proc.kill()
        except Exception:
            pass

    def __getattr__(self, name):
        """未定义的成员一律转给内部 MavBackend（cmd / pump / armed / wait_ready…）"""
        try:
            mav = self.__dict__["mav"]
        except KeyError:
            raise AttributeError(name) from None
        return getattr(mav, name)

    # ---------------- 解析 + 积分 ----------------
    def _read(self):
        """把管道**一次排空**，然后只积分最新的一帧（零阶保持）

        ⚠️ 两个坑，都是实测踩出来的：
        1. 每次只 `os.read` 64 KB 是**不够的**：`joint_state` 是 1000 Hz × ~4 KB
           ≈ **4 MB/s** 的文本流，而 20 Hz 轮询 × 64 KB 只有 1.3 MB/s
           → 管道里积压几秒 → 里程计输出**滞后现实数秒** → 闭环必然发散。
           这个假象还会伪装成「仿真 RTF≈0.4」，其实仿真跑的是实时。
        2. 不需要逐帧积分。50 ms 内的轮速几乎不变，用**最新一帧 + 时间戳差**
           做零阶保持即可，CPU 恒定，且时间轴始终贴着现实。
        """
        data = self._drain_all()
        if data:
            self._buf += data
        if len(self._buf) < 2048:
            return
        tail = self._buf[-(48 << 10):]          # 只看尾部，防止缓冲无限增长
        parts = tail.split(b"\nheader {")
        if len(parts) < 2:
            self._buf = tail
            return
        newest = parts[-2]                       # 最后一个**完整**块
        self._buf = b"\nheader {" + parts[-1]     # 可能被截断的尾块留到下轮

        t_new = self._stamp(newest)
        if t_new is None:
            return
        if self.t_last is None:
            self.t_last = t_new
            return
        dt = t_new - self.t_last
        self.t_last = t_new
        if dt <= 0 or dt > 1.0:                  # 时间戳异常/仿真暂停
            self.n_jump += 1
            return
        self._integrate(newest, dt)

    def _drain_all(self):
        chunks = []
        fd = self._proc.stdout.fileno()
        while True:
            try:
                b = os.read(fd, 1 << 16)
            except (BlockingIOError, OSError):
                break
            if not b:
                break
            chunks.append(b)
        return b"".join(chunks)

    @staticmethod
    def _stamp(block):
        m = re.search(rb"stamp\s*\{\s*sec:\s*(-?\d+)\s*nsec:\s*(-?\d+)", block)
        if not m:
            return None
        return int(m.group(1)) + int(m.group(2)) * 1e-9

    def _integrate(self, block, dt):
        block = block.decode("utf-8", "ignore") if isinstance(block, bytes) else block
        names = list(self.sides[0]) + list(self.sides[1])
        v = {}
        for jm in re.finditer(r'name:\s*"(joint\d+)"', block):
            if jm.group(1) not in names:
                continue
            vm = re.search(r"velocity:\s*(-?[\d.eE+\-]+)",
                           block[jm.end(): jm.end() + 800])
            if vm:
                v[jm.group(1)] = float(vm.group(1))
        if len(v) < len(names):
            return

        vr = 0.5 * sum(v[j] for j in self.sides[0]) * self.wheel_r * self.scale
        vl = 0.5 * sum(v[j] for j in self.sides[1]) * self.wheel_r * self.scale
        v_body = 0.5 * (vr + vl)
        w_enu = (vr - vl) / self.track * self.skid

        x, y, psi = self.enu
        psi2 = psi + w_enu * dt
        mid = 0.5 * (psi + psi2)           # 中点积分，转弯时不丢里程
        x += v_body * math.cos(mid) * dt
        y += v_body * math.sin(mid) * dt
        self.enu = [x, y, psi2]
        self.dist += abs(v_body) * dt
        self.n_samples += 1


# ====================================================================
# 几何：折线 + 纯跟踪
# ====================================================================
class Polyline:
    """NED 平面折线，支持「已知当前点 → 最近投影弧长 → 前视点」"""

    def __init__(self, pts):
        pts = [np.asarray(p, float) for p in pts]
        if len(pts) < 2:
            raise ValueError("折线至少 2 个点")
        self.pts = pts
        self.seg = []
        s = 0.0
        for a, b in zip(pts[:-1], pts[1:]):
            L = float(np.hypot(*(b - a)))
            self.seg.append((a, b, L, s))
            s += L
        self.total = s

    def at(self, s):
        s = clamp(s, 0.0, self.total)
        for i, (a, b, L, s0) in enumerate(self.seg):
            if s <= s0 + L or i == len(self.seg) - 1:
                if L < 1e-9:
                    return a.copy()
                return a + (b - a) * ((s - s0) / L)
        return self.pts[-1].copy()

    def project(self, p):
        """→ (弧长 s, 横向偏差 d)"""
        p = np.asarray(p, float)
        best_s, best_d = 0.0, float("inf")
        for a, b, L, s0 in self.seg:
            if L < 1e-9:
                d = float(np.hypot(*(p - a)))
                if d < best_d:
                    best_s, best_d = s0, d
                continue
            u = b - a
            t = clamp(float(np.dot(p - a, u)) / (L * L), 0.0, 1.0)
            d = float(np.hypot(*(p - (a + u * t))))
            if d < best_d:
                best_s, best_d = s0 + t * L, d
        return best_s, best_d

    def remaining(self, p):
        s, _ = self.project(p)
        return self.total - s


class PurePursuit:
    """纯跟踪：几何曲率 κ = 2·sin(α)/Ld → 偏航率 ω = v·κ

    产出的是**期望的真实** (v_body, ω)。换算成 MAVLink 指令（含打滑补偿）
    由 DriveController.send_vehicle() 负责——两层分开，便于单独验算。
    """

    def __init__(self, path, v_cruise=V_CRUISE, ld_k=LD_K, ld_min=LD_MIN,
                 slow_r=SLOW_R, turn_first=TURN_FIRST, k_turn=K_HEADING,
                 v_min=V_MIN, w_max=W_TRUE_MAX):
        self.path = path
        self.v_cruise = v_cruise
        self.ld_k = ld_k
        self.ld_min = ld_min
        self.slow_r = slow_r
        self.turn_first = turn_first
        self.k_turn = k_turn
        self.v_min = v_min
        self.w_max = w_max

    def ld(self, v):
        return max(self.ld_min, self.ld_k * abs(v))

    def step(self, n, e, psi):
        """→ (v_body, w_true, alpha, d_lat, remain)"""
        s, d_lat = self.path.project((n, e))
        remain = self.path.total - s

        la = self.path.at(s + self.ld(self.v_cruise))
        dn, de = la[0] - n, la[1] - e
        dist_la = max(1e-3, math.hypot(dn, de))
        alpha = wrap_pi(math.atan2(de, dn) - psi)

        if abs(alpha) > self.turn_first:
            # 方向差太多：先原地转，别画大圈
            return 0.0, clamp(self.k_turn * alpha, -self.w_max, self.w_max), \
                alpha, d_lat, remain

        v = self.v_cruise * max(0.0, math.cos(alpha))
        v *= min(1.0, remain / self.slow_r) if self.slow_r > 0 else 1.0
        if remain > ARRIVE_R and v < self.v_min:
            v = self.v_min
        w = clamp(v * 2.0 * math.sin(alpha) / dist_la, -self.w_max, self.w_max)
        return v, w, alpha, d_lat, remain


# ====================================================================
# 控制器
# ====================================================================
class DriveResult:
    __slots__ = ("arrived", "t", "err_ekf", "err_gz", "yaw_err_deg",
                 "goal", "psi_goal_deg", "path_len", "time_to")

    def __init__(self, **kw):
        for k in self.__slots__:
            setattr(self, k, kw.get(k))

    def as_dict(self):
        return {k: getattr(self, k) for k in self.__slots__}

    def __repr__(self):
        return (f"DriveResult(arrived={self.arrived}, t={self.t:.2f}s, "
                f"err_ekf={self.err_ekf:.3f}m, err_gz={self.err_gz}m, "
                f"yaw_err={self.yaw_err_deg:+.1f}°)")


# 模块侧换算常数（px4_changes/ground_drive/module.yaml 的默认值）
# ⚠️ 2026-12-05 更正：GD_YAW_GAIN 默认值是 **1.5**，不是 0.15。
#    0.15 是 GD_STICK_DZ（摇杆死区）的默认值 —— 两者读串过，导致
#    把「转向能力」误算成 0.0675 rad/s（实际是 1.5×0.45 = 0.675）。
GD_MAX_SPEED = 1.40      # GD_MAX_SPEED：fwd=1 时的底盘线速度 m/s　⚠️ 必须与 airframe 的 AT_MAX_SPEED 一致（2026-12-05 由 1.20 提到 1.40）
# ⚠️ GD_YAW_GAIN 用 module.yaml 的**默认值 1.5**，不要运行时改大。
#
# 历史：曾以为「转向量只有应有的 6.6%，必须把增益抬到上限 5.0 才能穿透死区」，
# 并在 009 地面段通过 PARAM_SET 设成 5.0。**这个判断是错的**，两处证据：
#   ① ground_drive.cpp 文件头（已知限制）明确列出「GD_YAW_GAIN 1.5→5.0」
#     属于**实测无效的手段**（成功率仍在 17~40% 徘徊）；
#   ② 2026-12-05 A/B 实测（arm_steer_ab.py，增益保持 1.5）：
#        摆臂 0°  → +3.12 °/s
#        摆臂 34° → +29.85 °/s（9.57 倍）
#      真正的变量是**摆臂角**（W/L 0.79 → 0.82 的几何跃变），不是增益。
# 所以这里恢复 1.5，与模块默认值一致；`McBackend.send()` 除以它即可
# 把「期望偏航率 rad/s」换算成摇杆 [-1,1]。
GD_YAW_GAIN = 1.5        # module.yaml 默认值（= 满舵 w_cmd 5.0 rad/s 的 1/1.5）

# 纵向摇杆的构型符号：`mc_fwd > 0` 要变成哪个方向的 pitch。
#
# 历史：2026-12-04 在**摆臂 0°**（桨位）下实测 `mc_fwd=+0.5` → 沿航向 −6.26 m
# （倒退），于是硬编码了一个取反。那个取反是**0° 构型专属**的：
# 0° 时轮轴近乎竖直，轮盘平贴地面，四轮的滚动方向与 mux 的
# `<wheel_signs>1 1 1 1</wheel_signs>` 约定不一致。
#
# 2026-12-05 把摆臂真正折到 34°（地面工作角）后复测：
#   · 转向 29.3 °/s（vs 0° 的 4.76 °/s，6.2 倍）—— 转向符号不变
#   · 但**直行方向反了**：航向 175.5°，实际位移却 +n（沿航向投影 −18.74 m）
#   ⇒ 34° 下轮轴方向正常，`mc_fwd` 正就应该前进，不能再取反。
#
# 所以把它提成常量：34° 构型用 +1；若将来回到 0° 构型实验，改回 −1。
MC_FWD_SIGN = 1.0
GD_STICK_DZ = 0.15       # GD_STICK_DZ：摇杆死区（|v|<=dz 归零，大于则重映射）


def dz_compensate(v: float, dz: float = GD_STICK_DZ) -> float:
    """逆掉 ground_drive 的摇杆死区重映射。

    模块侧：
        a = |v|;  if (a <= dz) out = 0;
        else out = (a - dz) / (1 - dz)          ← [dz,1] 压到 [0,1]

    所以直接发 0.5 实际只有 0.41（衰减 18%），发 0.1 直接变成 0（丢失）。
    这里做逆映射：想让模块输出 v，就发 `dz + |v|·(1-dz)`。
    """
    if abs(v) < 1e-9:
        return 0.0
    a = dz + min(1.0, abs(v)) * (1.0 - dz)
    return math.copysign(min(1.0, a), v)


class McBackend:
    """把已有的 `MavBackend` 包装成 `DriveController` 能用的**摇杆**后端。

    为什么需要它：`AUTO.EXTERNAL1` 下 PX4 的 `ground_drive` 只读
    `manual_control_setpoint`，**不接受** `SET_POSITION_TARGET_LOCAL_NED`
    （那是 offboard 通道，`MavBackend.send()` 用的就是它）。

    映射关系（与 ground_drive.cpp 对齐）：
        fwd   = applyStickDeadzone(pitch) + applyStickDeadzone(throttle)
              → v_cmd = GD_MAX_SPEED × fwd
        w_cmd = GD_YAW_GAIN × applyStickDeadzone(roll)
    所以：
        mc_fwd   = v_cmd / GD_MAX_SPEED
        mc_steer = yaw_cmd / GD_YAW_GAIN

    注意 `poll()` 里两个通道都会过 `dz_compensate()`，否则小信号的转向
    会被模块的死区直接归零、大信号也会衰减 15~18%。
    """

    def __init__(self, mav: MavBackend):
        self.mav = mav

    def pose(self):
        return self.mav.pose()

    def poll(self):
        self.mav.poll()

    def pump(self, secs):
        self.mav.pump(secs)

    def send(self, v_cmd, yaw_cmd):
        self.mav._last_cmd = (v_cmd, yaw_cmd)
        self.mav.mc_fwd = clamp(v_cmd / GD_MAX_SPEED, -1.0, 1.0)
        self.mav.mc_steer = clamp(yaw_cmd / GD_YAW_GAIN, -1.0, 1.0)

    def send_roll(self, v_cmd, roll):
        """直接用【舵量】下发：`roll` 已由调用方按**实测 ω(roll) 曲线**反解。

        ⚠️ 为什么需要这个：`send()` 里的 `yaw_cmd / GD_YAW_GAIN` 假设
        `ω = AT_YAW_GAIN × roll = 1.5 × roll`，但底盘实测只有
        `ω ≈ 0.55 × roll`（满舵 pivot 0.526 rad/s）—— 差 2.9 倍。
        2026-12-05 实测：地面段因此只拿到 38% 的转向能力（期望 30 °/s，
        实际 11 °/s）。需要精确控制偏航率时必须走这个入口。
        """
        self.mav._last_cmd = (v_cmd, roll)
        self.mav.mc_fwd = clamp(v_cmd / GD_MAX_SPEED, -1.0, 1.0)
        self.mav.mc_steer = clamp(roll, -1.0, 1.0)


class DriveController:
    """地面位姿闭环：`drive_to(n, e, psi)` / `follow(route)`

    backend 只要求两个方法：`pose() → (n, e, psi_ned)`、`send(v_body, yaw_cmd)`。
    真机换定位源时（EKF / 轮式里程计 / GPS），换个 backend 即可。
    """

    def __init__(self, backend, v_cruise=V_CRUISE, v_gain=V_GAIN,
                 skid_pos=SKID_POS, skid_neg=SKID_NEG,
                 arrive_r=ARRIVE_R, w_max=W_TRUE_MAX, yaw_cmd_max=YAW_CMD_MAX,
                 psi_tol=PSI_TOL, dt=0.05, verbose=True,
                 sleep=None, truth=True):
        self.backend = backend
        self.v_cruise = v_cruise
        self.v_gain = max(1e-3, v_gain)
        self.skid_pos = max(1e-3, skid_pos)
        self.skid_neg = max(1e-3, skid_neg)
        self.arrive_r = arrive_r
        self.w_max = w_max
        self.yaw_cmd_max = yaw_cmd_max
        self.psi_tol = psi_tol
        self.dt = dt
        self.verbose = verbose
        self.log = []
        # 离线自测时传 sleep=lambda s: None（无墙钟延迟）、truth=False（不读 Gazebo）
        self._sleep = sleep or time.sleep
        self.truth = truth

    # ---------------- 标定换算 ----------------
    def send_vehicle(self, v_body, w_true):
        """(期望真实速度, 期望真实偏航率) → MAVLink 指令（含打滑前馈）"""
        v_cmd = clamp(v_body / self.v_gain, -V_CMD_MAX, V_CMD_MAX)
        if abs(w_true) < 1e-4:
            yaw_cmd = 0.0
        else:
            skid = self.skid_pos if w_true > 0 else self.skid_neg
            yaw_cmd = clamp(w_true / skid, -self.yaw_cmd_max, self.yaw_cmd_max)
        self.backend.send(v_cmd, yaw_cmd)

    def stop(self):
        self.send_vehicle(0.0, 0.0)

    # ---------------- 主接口 ----------------
    def _cruise(self, path, timeout=60.0, label=""):
        """沿**整条折线**跑一次连续纯跟踪（不在中间航点停车）

        → (arrived, t_move, travelled)
        """
        pp = PurePursuit(path, v_cruise=self.v_cruise, w_max=self.w_max)
        t0 = time.time()
        prev = np.array(self.backend.pose()[:2], float)
        travelled = 0.0
        arrived = False

        while time.time() - t0 < timeout:
            self.backend.poll()
            cn, ce, cpsi = self.backend.pose()
            remain = path.remaining((cn, ce))
            if remain <= self.arrive_r:
                arrived = True
                break
            v, w, alpha, d_lat, _ = pp.step(cn, ce, cpsi)
            self.send_vehicle(v, w)
            travelled += float(np.hypot(cn - prev[0], ce - prev[1]))
            prev = np.array([cn, ce], float)
            self.log.append(dict(tag=label, t=time.time() - t0, n=cn, e=ce,
                                 psi=cpsi, v=v, w=w, alpha=alpha,
                                 d_lat=d_lat, remain=remain,
                                 wt=time.time()))    # 墙钟：离线对齐真值用
            self._sleep(self.dt)

        self.stop()
        t_move = time.time() - t0
        self._pump_if_possible(0.30)
        return arrived, t_move, travelled

    def drive_to(self, n, e, psi=None, timeout=60.0, label=""):
        """开到 (n, e) [NED]，可选转到航向 psi（rad，NED）。

        终点判据是**位置**，所以速度增益误差只会改变耗时，不影响精度。
        """
        return self.follow([(n, e)], psi=psi, timeout=timeout, label=label)[0]

    def follow(self, route, psi=None, timeout=60.0, label=""):
        """连跑航点：route = [(n, e), ...]

        **整条折线只跑一次循环**（真·纯跟踪）：中间航点不停车、不减速，
        靠前视点(Ld)自动切弯；只有终点才减速停车。
        """
        t0 = time.time()
        route = [(float(a), float(b)) for a, b in route]
        p0 = np.array(self.backend.pose()[:2], float)
        path = Polyline([p0] + [np.array(p, float) for p in route])
        arrived, t_move, travelled = self._cruise(
            path, timeout=timeout, label=label)

        # 末端对准航向（原地转）
        yaw_err = None
        if psi is not None:
            yaw_err = self._align_heading(psi, timeout=max(8.0, timeout * 0.3))

        # 量终点误差
        cn, ce, cpsi = self.backend.pose()
        goal = np.array(route[-1], float)
        err_ekf = float(np.hypot(goal[0] - cn, goal[1] - ce))
        gz = gz_pose_enu() if self.truth else None
        err_gz = None
        if gz:
            gn, ge, gpsi = enu_to_ned(gz)
            err_gz = float(np.hypot(goal[0] - gn, goal[1] - ge))
            if psi is not None:
                yaw_err = wrap_pi(psi - gpsi)     # 用真值判航向
        elif psi is not None and yaw_err is None:
            yaw_err = wrap_pi(psi - cpsi)

        r = DriveResult(arrived=arrived, t=time.time() - t0,
                        err_ekf=err_ekf, err_gz=err_gz,
                        yaw_err_deg=math.degrees(yaw_err) if yaw_err is not None else None,
                        goal=(goal[0], goal[1]),
                        psi_goal_deg=math.degrees(psi) if psi is not None else None,
                        path_len=travelled, time_to=t_move)
        if self.verbose:
            eg = "n/a" if err_gz is None else f"{err_gz:.3f} m"
            ye = "" if r.yaw_err_deg is None else f"  航向差 {r.yaw_err_deg:+.1f}°"
            n_leg = len(route)
            tag = f"{label}" if label else f"{n_leg} 航点"
            print(f"  {tag} → ({goal[0]:+.2f},{goal[1]:+.2f})  "
                  f"{'到位' if arrived else '⚠️超时'}  {r.time_to:5.1f} s  "
                  f"误差 EKF {err_ekf:.3f} m / 真值 {eg}{ye}")
        self._pump_if_possible(0.20)
        return [r]

    # ---------------- 内部 ----------------
    def _align_heading(self, psi, timeout=15.0):
        """原地转到 psi（NED），返回剩余误差 rad

        循环判据用 `psi_tol/2`（默认 4°）——留一半给惯性超调，
        实测惯性过冲约 +2°，最终能落在 3~5° 内。
        """
        tol = self.psi_tol * 0.5
        t0 = time.time()
        err = 0.0
        while time.time() - t0 < timeout:
            self.backend.poll()
            _n, _e, cpsi = self.backend.pose()
            err = wrap_pi(psi - cpsi)
            if abs(err) < tol:
                break
            w = clamp(K_HEADING * err, -self.w_max, self.w_max)
            self.send_vehicle(0.0, w)      # v=0 纯自转（ground_calib 已验证可行）
            self._sleep(self.dt)
        self.stop()
        self._pump_if_possible(0.25)
        return err

    def _pump_if_possible(self, secs):
        """MAV 后端需要持续发心跳，离线后端不需要"""
        p = getattr(self.backend, "pump", None)
        if p:
            p(secs)


def enter_ground_mode(backend, arm_deg=34.0, gear_wait=1.8, wait=40.0):
    """解锁 → 摆臂 34° → 档位地面 → EXTERNAL1（顺序不可换）

    ⚠️ 顺序坑：187 在**未解锁**时无效（mixer 走 DIS 值）；而先解锁再让 mux 进
       地面模式，才能在解锁瞬间不驱动螺旋桨。
    """
    if not backend.wait_ready(timeout=wait):
        raise RuntimeError(f"SITL {wait:.0f} s 内未就绪")

    backend.set_msg_interval(32, 50)     # LOCAL_POSITION_NED
    backend.set_msg_interval(30, 50)     # ATTITUDE
    backend.pump(0.4)

    # ARM —— 必须重试：`wait_ready` 只保证"有位置、有心跳"，而 commander 的
    # 健康检查（EKF 初始化、传感器一致性）会稍晚才通过，此时发 ARM 会被
    # `Arming denied: Resolve system health failures first` 拒掉。
    ok_arm = False
    for attempt in range(1, 13):
        backend.cmd(400, 1.0)            # ARM
        backend.pump(1.0)
        if backend.armed:
            ok_arm = True
            if attempt > 1:
                print(f"  解锁成功（第 {attempt} 次尝试）")
            break
    if not ok_arm:
        raise RuntimeError("解锁失败：连续 12 次被拒，检查 EKF/健康状态")

    backend.cmd(187, arm_deg / 26.0 - 1.0, 0, 0, 0, 0, 0, 1.0)   # 摆臂
    backend.pump(3.5)
    backend.cmd(187, 1.0, 0, 0, 0, 0, 0, 2.0)                    # 档位→地面
    backend.pump(gear_wait)
    backend.cmd(176, 1.0, PX4_CUSTOM_MAIN_AUTO, float(PX4_CUSTOM_SUB_EXTERNAL1))
    backend.pump(0.6)

    mode = backend.custom_mode or 0
    ok = mode == 0x0B040000
    print(f"  armed={backend.armed}  custom_mode=0x{mode:08x}"
          f"{'' if ok else '  ⚠️ 期望 0x0b040000'}")
    return ok


# ====================================================================
# 离线自测（不需要仿真）
# ====================================================================
def offline_test(v_gain=V_GAIN, skid_pos=SKID_POS, skid_neg=SKID_NEG):
    """用一阶运动学模型验证控制律 + 标定换算是否正确"""
    print("=" * 66)
    print("离线自测：一阶运动学 + 打滑增益（不需要 SITL）")
    print(f"  被控对象：v_actual = {v_gain:.3f}·v_cmd，"
          f"ω_actual = {skid_pos:.3f}/{skid_neg:.3f}·ω_cmd")
    print("=" * 66)

    cases = []

    def run(name, start, goal, psi_goal, v_cruise=V_CRUISE):
        """直接调 drive_to()，跑的是**和实机同一条代码路径**

        两个开关让它能在墙钟 0 秒内跑完：
            sleep=lambda _s: None  → 不真的等 50 ms
            truth=False            → 不去读 Gazebo 真值
        """
        be = SimBackend(n=start[0], e=start[1], psi=start[2],
                        v_gain=v_gain, skid_pos=skid_pos, skid_neg=skid_neg)
        dc = DriveController(be, v_cruise=v_cruise, v_gain=v_gain,
                             skid_pos=skid_pos, skid_neg=skid_neg,
                             verbose=False, sleep=lambda _s: None, truth=False)
        r = dc.drive_to(goal[0], goal[1], psi=psi_goal, timeout=999.0, label=name)
        err = r.err_ekf
        herr = r.yaw_err_deg if r.yaw_err_deg is not None else 0.0
        ok = r.arrived and err < 0.30 and abs(herr) < 20.0
        cases.append((name, err, herr, ok))
        print(f"  {'✅' if ok else '❌'} {name:<22} 终点误差 {err:.3f} m  "
              f"航向差 {herr:+6.1f}°  "
              f"{'到位' if r.arrived else '⚠️超时'}")
        return err, herr

    run("直行 5 m（正北）", (0.0, 0.0, 0.0), (5.0, 0.0), None)
    run("斜向 (4,3) + 朝东 90°", (0.0, 0.0, 0.0), (4.0, 3.0), math.pi / 2)
    run("反向 (0,−5) + 朝南 180°", (0.0, 0.0, 0.0), (0.0, -5.0), math.pi)
    run("大角度起步（朝北去东）", (0.0, 0.0, 0.0), (0.0, 3.0), math.pi / 2)
    run("低速 0.25 m/s 走 3 m", (0.0, 0.0, 0.0), (3.0, 0.0), None, v_cruise=0.25)

    # ---- 连续纯跟踪：3 个航点不停车（L 形 + 回原点）----
    route = [(2.0, 0.0), (2.0, 2.0), (0.0, 2.0)]
    be = SimBackend(v_gain=v_gain, skid_pos=skid_pos, skid_neg=skid_neg)
    dc = DriveController(be, v_gain=v_gain, skid_pos=skid_pos,
                         skid_neg=skid_neg, verbose=False,
                         sleep=lambda _s: None, truth=False)
    r = dc.follow(route, timeout=999.0)[0]
    pass_err = [min(math.hypot(p["n"] - wp[0], p["e"] - wp[1]) for p in dc.log)
                for wp in route[:-1]]
    ok = r.arrived and r.err_ekf < 0.30 and max(pass_err) < 0.45
    cases.append(("L 形 3 航点连续跟踪", r.err_ekf, 0.0, ok))
    print(f"  {'✅' if ok else '❌'} {'L 形 3 航点连续跟踪':<18} "
          f"终点误差 {r.err_ekf:.3f} m  过点擦过 "
          f"{'/'.join(f'{d:.2f}' for d in pass_err)} m  "
          f"{'到位' if r.arrived else '⚠️超时'}")

    bad = [c for c in cases if not c[3]]
    print(f"\n离线自测：{len(cases) - len(bad)}/{len(cases)} 通过"
          f"（判据：到位 且 终点 < 0.30 m 且航向差 < 20°）")
    return 0 if not bad else 1


# ====================================================================
# CLI
# ====================================================================
def parse_route(s):
    pts = []
    for chunk in s.replace(" ", "").split(";"):
        if not chunk:
            continue
        n, e = chunk.split(",")
        pts.append((float(n), float(e)))
    return pts


def main():
    ap = argparse.ArgumentParser(
        description="地面「开到 (x,y,ψ)」纯跟踪闭环（NED 系，ψ 顺时针为正）")
    ap.add_argument("--to", default=None, help="单个目标 'N,E'（NED，米）")
    ap.add_argument("--psi", type=float, default=None,
                    help="到位后航向（度，NED：0=北，+90=东）")
    ap.add_argument("--route", default=None, help="航点串 'n,e;n,e;...'")
    ap.add_argument("--vmax", type=float, default=V_CRUISE, help="巡航速度 m/s")
    ap.add_argument("--timeout", type=float, default=60.0,
                    help="整条路线（不是每段）的超时秒数")
    ap.add_argument("--arrive", type=float, default=ARRIVE_R, help="到位半径 m")
    ap.add_argument("--arm-deg", type=float, default=34.0, help="地面摆臂角（度）")
    ap.add_argument("--v-gain", type=float, default=V_GAIN,
                    help=f"速度增益（实测 0.905，默认 {V_GAIN}）")
    ap.add_argument("--skid-pos", type=float, default=SKID_POS)
    ap.add_argument("--skid-neg", type=float, default=SKID_NEG)
    ap.add_argument("--no-enter", action="store_true",
                    help="假定已在地面模式（不再解锁/摆臂/切档）")
    ap.add_argument("--wait", type=float, default=90.0,
                    help="等 SITL 就绪的秒数（冷启动 Gazebo 较慢）")
    ap.add_argument("--keep-armed", action="store_true", help="结束时不解锁")
    ap.add_argument("--offline", action="store_true", help="离线自测，不连仿真")
    ap.add_argument("--poser", choices=("ekf", "odom"), default="ekf",
                    help="闭环反馈用哪路位姿：ekf（默认）/ odom（轮式里程计）")
    ap.add_argument("-o", "--out", default="/tmp/drive_run.json")
    args = ap.parse_args()

    if args.offline:
        rc = offline_test(args.v_gain, args.skid_pos, args.skid_neg)
        return rc

    psi = math.radians(args.psi) if args.psi is not None else None

    if args.route:
        route = parse_route(args.route)
    elif args.to:
        n, e = [float(x) for x in args.to.replace(" ", "").split(",")]
        route = [(n, e)]
    else:
        # 默认演示：开 5 m 到点（P1 验收条件）
        route = [(5.0, 0.0)]
        print("（未指定 --to/--route，默认演示：正北 5 m）")

    mav = MavBackend()
    odom = None
    try:
        if not args.no_enter:
            print("进入地面模式…")
            enter_ground_mode(mav, arm_deg=args.arm_deg, wait=args.wait)
        else:
            if not mav.wait_ready(timeout=args.wait):
                print("SITL 未就绪")
                return 1
            mav.set_msg_interval(32, 50)
            mav.set_msg_interval(30, 50)
            mav.pump(0.4)

        # 选位姿源：默认 EKF；--poser odom 时用轮式里程计（需从 EKF 取一次种子）
        pos_src = mav
        src_name = "EKF"
        if args.poser == "odom":
            print("启动轮式里程计位姿源（/airground/joint_state）…")
            odom = OdometryBackend(mav=mav, seed=mav.pose())
            odom.pump(1.5)
            if odom.n_samples < 10:
                print(f"  ⚠️ 只收到 {odom.n_samples} 帧关节数据，退回 EKF")
                odom.close()
                odom = None
            else:
                sd = odom.enu
                print(f"  种子 NED=({mav.pose()[0]:+.3f},{mav.pose()[1]:+.3f})  "
                      f"已积 {odom.n_samples} 帧  估计 ENU=({sd[0]:+.3f},{sd[1]:+.3f})")
                pos_src = odom
                src_name = "ODOM"

        n0, e0, p0 = pos_src.pose()
        gz0 = gz_pose_enu()
        print(f"起点 {src_name} NED=({n0:+.2f},{e0:+.2f}) "
              f"ψ={math.degrees(p0):+.1f}°", end="")
        if gz0:
            gn, ge, gp = enu_to_ned(gz0)
            print(f"  真值 NED=({gn:+.2f},{ge:+.2f}) ψ={math.degrees(gp):+.1f}°")
        else:
            print("  （真值读取失败）")

        dc = DriveController(pos_src, v_cruise=args.vmax, v_gain=args.v_gain,
                             skid_pos=args.skid_pos, skid_neg=args.skid_neg,
                             arrive_r=args.arrive)
        print(f"\n路线（NED）：{route}"
              + (f"   终点航向 {args.psi:+.0f}°" if psi is not None else ""))
        print(f"Vmax {args.vmax:.2f} m/s   打滑前馈 ×{1 / args.skid_pos:.2f}/"
              f"×{1 / args.skid_neg:.2f}\n")

        res = dc.follow(route, psi=psi, timeout=args.timeout)[0]

        # ---------------- 汇总 ----------------
        print("\n=== 汇总 ===")
        print(f"到位：{'是' if res.arrived else '⚠️否（超时）'}   行驶 {res.path_len:.2f} m"
              f"   总耗时 {res.t:.1f} s（其中航行 {res.time_to:.1f} s）")
        if res.err_gz is not None:
            print(f"终点误差（Gazebo 真值）：**{res.err_gz:.3f} m**")
        else:
            print("终点误差（Gazebo 真值）：读取失败")
        print(f"终点误差（{src_name}）{' ' * max(0, 5 - len(src_name))}"
              f"：{res.err_ekf:.3f} m")
        if res.yaw_err_deg is not None:
            print(f"航向误差              ：{res.yaw_err_deg:+.1f}°")

        # 用里程计闭环时，顺手给出「里程计 vs EKF」的估计偏差（= 漂移）
        if odom is not None:
            on, oe, _ = odom.pose()
            en, ee, _ = mav.pose()
            print(f"\n里程计 vs EKF 估计差：Δn {on - en:+.3f} m  "
                  f"Δe {oe - ee:+.3f} m  |Δ| {math.hypot(on - en, oe - ee):.3f} m")
            print(f"里程计累计路程 {odom.dist:.2f} m（{odom.n_samples} 帧，"
                  f"跳帧 {odom.n_jump}）")

        # 多航点：报告每个中间点被"擦过"的最近距离
        if len(route) > 1 and dc.log:
            print("\n 中途过点误差（最近距离）：")
            for i, wp in enumerate(route[:-1]):
                dmin = min(math.hypot(r["n"] - wp[0], r["e"] - wp[1])
                           for r in dc.log)
                print(f"   航点{i} ({wp[0]:+.2f},{wp[1]:+.2f})  擦过 {dmin:.3f} m")

        worst = res.err_gz if res.err_gz is not None else res.err_ekf
        passed = res.arrived and worst < 0.30
        print(f"\n{'✅ PASS' if passed else '❌ FAIL'}："
              f"判据「到位 且 终点误差 < 0.30 m」（实测 {worst:.3f} m）")

        with open(args.out, "w") as f:
            json.dump(dict(args=vars(args), start=[n0, e0, p0], gz0=gz0,
                           result=res.as_dict(), log=dc.log), f)
        print(f"已保存 {args.out}")
        return 0 if passed else 1

    finally:
        if odom is not None:
            odom.close()
        if not args.keep_armed:
            mav.cmd(400, 0.0)
            mav.pump(0.8)
            print("已上锁")


if __name__ == "__main__":
    sys.exit(main())
