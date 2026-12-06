#!/usr/bin/env python3
"""
fold_touchdown_test.py —— SITL 带速触地时序实验（不依赖遥控器）

流程：
  起飞到 2 m → Offboard 加速到 0.5 m/s 前飞 → 以 0.15 m/s 下降
  → 距地 0.20 m：发 187 param7=2（档位舵机开始走 45°→135°，约 1 s）
  → 距地 0.09 m：DO_SET_MODE EXTERNAL1（实测模式切换延迟仅 ~0.05~0.13 s）
  → 模块在 0.05 m 断桨、0.02 m 判定接地，之后一直管到地面跟踪
  → 记录切档/切模式/断桨/触地四点的高度、速度与掉速

为什么档位命令要提前到 0.20 m：
  mux 按【档位舵机的实际行程角】判模式（<mode_travel_s>=1 s），行程期间桨照常
  工作、行程走完才切到轮。所以要“行程正好在断桨高度结束”，就得提前
  gear_travel × 下降率 = 1.0 × 0.15 = 0.15 m 发命令。

为什么切 ext2 要贴着地面（0.09 m）：
  桨阶段模块直写 actuator_motors，等于剥夺了姿态环，是【开环】的。
  实测开环 0.79 s → vn 0.5→3.2 m/s、vd 0.15→1.9 m/s。必须 < 0.3 s。

前置：
  1) 另一个终端跑 `./scripts/run_sitl.sh`
  2) PX4 控制台里能看到 `phase 0/1/2` 与 `gear travel START` 日志

用法：
    python3 fold_touchdown_test.py [--speed 0.5] [--descent 0.15]
                                   [--gear-h 0.20] [--switch-h 0.09] [--gear-travel 1.0]
"""

import argparse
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

PORT = 18570
LOCAL = 14554          # 独立端口，避开 QGC(14550)/joystick(14551)/yaw_test(14553)

PX4_CUSTOM_MAIN_AUTO = 4
PX4_CUSTOM_MAIN_OFFBOARD = 6
PX4_CUSTOM_MAIN_POSCTL = 3
PX4_CUSTOM_SUB_EXTERNAL1 = 11     # 见 PX4地面驱动方案.md：DO_SET_MODE 用 sub=11

PARTITION = os.environ.get("GZ_PARTITION", "fold")
GZ_WORLD = "airground"


def _q2R(q):
    """四元数 (x,y,z,w) -> 3x3 旋转矩阵"""
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def fold_profile(t, total_deg, T, acc_ratio=0.25, shape="trap"):
    """摆臂目标角随时间的曲线。

    shape="trap" — 梯形速度：加速段 → 匀速巡航 → 减速段（慢-快-慢）
        真舵机带位置环、有过流/限速时就是这种响应：误差大→满速，
        快到位→回退，中间段恒速。比线性斜坡真实得多。
    shape="ramp" — 匀速直线（到点硬拐角，不太真实，保留做 A/B）
    shape="step" — 阶跃（仿真 PID 会自己冲出 289 ms/177 °/s 的非物理波形）

    acc_ratio 是【单侧】加速时间占全程的比例；0.25 → 加速 25%、巡航 50%、减速 25%。
    梯形面积 = v_peak × (T − t_a) ⇒ v_peak = total_deg / (T − t_a)。
    """
    if shape == "step" or T <= 0:
        return float(total_deg)
    if shape == "ramp":
        return min(total_deg, total_deg * t / max(T, 1e-6))
    ta = max(1e-6, acc_ratio * T)
    if 2.0 * ta >= T:          # 参数不合理时退化成三角形
        ta = T / 2.0
    vpk = total_deg / (T - ta)
    a = vpk / ta
    if t <= 0.0:
        return 0.0
    if t >= T:
        return float(total_deg)
    if t < ta:
        return 0.5 * a * t * t
    if t < T - ta:
        return 0.5 * a * ta * ta + vpk * (t - ta)
    tau = T - t
    return total_deg - 0.5 * a * tau * tau


class Recorder:
    """后台录 Gazebo 话题（`gz topic -e` 文本流），供 touchdown_analyze.py 解析。

    pose/info    ~56 Hz  含 base_link / link1..link10 在【模型系】的位姿
                         + 模型在世界系的位姿 —— 足够反推摆臂角与轮缘间隙
    prop_speed  ~238 Hz  4 个桨的指令，用来判定“桨是否还在出力”
    joint_state 1000 Hz  太大不录（位姿已可反推关节角）

    ⚠️ Gazebo 本世界的 server.config 虽已加载 contact-system，
       但 `/world/<w>/contact` 实测不存在 —— 所以“哪部分先落地”
       改用最低轮缘间隙的几何判据（见 touchdown_analyze.py）。
    """

    TOPICS = {"pose": "/world/%s/pose/info" % GZ_WORLD,
              "prop": "/airground_0/command/prop_speed"}

    def __init__(self, out_dir):
        self.out_dir = out_dir
        self.files = []
        self.procs = []
        self.paths = {}

    def start(self):
        env = dict(os.environ, GZ_PARTITION=PARTITION)
        os.makedirs(self.out_dir, exist_ok=True)
        for tag, topic in self.TOPICS.items():
            path = os.path.join(self.out_dir, "%s.txt" % tag)
            f = open(path, "w")
            p = subprocess.Popen(["stdbuf", "-oL", "gz", "topic", "-e", "-t", topic],
                                 stdout=f, stderr=subprocess.DEVNULL, env=env)
            self.procs.append(p)
            self.files.append(f)
            self.paths[tag] = path
        return self

    # ---- 实时真值：最低轮缘离地间隙 -------------------------------------
    # ⚠️ 为什么不能再用 EKF 的 z：
    #    折展到 34° 后模块的 `above` 会自己跳（land_detected 一旦误判就刷新
    #    _z_ground），实测出现 vd=3.7 m/s、above 在 82 ms 内掉 0.24 m 这种
    #    物理上不可能的读数。触发时序必须用 Gazebo 真值。
    _TAIL = 24000          # 每条 pose 消息约 1.3 KB，读尾部 24 KB 足够

    def latest(self):
        """返回 (sim_t, body_z, rim_min) —— 均为 Gazebo 真值；失败返回 None"""
        path = self.paths.get("pose")
        if not path:
            return None
        try:
            size = os.path.getsize(path)
        except OSError:
            return None
        if size < 2000:
            return None
        try:
            with open(path, "rb") as f:
                f.seek(max(0, size - self._TAIL))
                buf = f.read().decode("utf-8", "ignore")
        except OSError:
            return None

        chunks = buf.split("header {")
        # 最后一块可能只写了一半 -> 取倒数第二块
        ch = chunks[-2] if len(chunks) >= 2 else None
        if not ch:
            return None
        m = re.search(r"stamp\s*\{\s*sec:\s*(-?\d+)\s*nsec:\s*(-?\d+)", ch)
        ts = (int(m.group(1)) + int(m.group(2)) * 1e-9) if m else None

        poses = {}
        for pm in re.finditer(r"\npose \{(.*?)\n\}", ch, re.S):
            blk = pm.group(1)
            nm = re.search(r'name:\s*"([^"]+)"', blk)
            if not nm or nm.group(1).endswith("_visual"):
                continue

            def g(sec, key, dflt):
                s = re.search(sec + r"\s*\{(.*?)\}", blk, re.S)
                if not s:
                    return dflt
                mm = re.search(key + r":\s*(-?[\d.eE+\-]+)", s.group(1))
                return float(mm.group(1)) if mm else dflt

            poses[nm.group(1)] = (
                np.array([g("position", "x", 0.0), g("position", "y", 0.0),
                          g("position", "z", 0.0)]),
                np.array([g("orientation", "x", 0.0), g("orientation", "y", 0.0),
                          g("orientation", "z", 0.0), g("orientation", "w", 1.0)]))

        if "airground_0" not in poses:
            return None
        pb, qb = poses["airground_0"]
        Rb = _q2R(qb)
        rim = []
        for w in ("link5", "link6", "link7", "link8"):
            if w not in poses:
                continue
            pl, ql = poses[w]
            Rl = _q2R(ql)
            c = pb + Rb @ (pl + Rl @ np.array([0.0, 0.0, -0.007]))
            nz = abs((Rb @ Rl)[:, 2][2])
            rim.append(c[2] - (0.040 * math.sqrt(max(0.0, 1.0 - nz * nz)) + 0.017 * nz))
        if not rim:
            return None
        return ts, float(pb[2]), float(min(rim))

    # ==== 2026-12-06 新增：004 同轴记录用（不改 latest() 签名）====
    def _read_tail(self, tag, tail_bytes):
        """读某个 topic 文件尾部最后一条完整消息（按 'header {' 分块）。"""
        path = self.paths.get(tag)
        if not path:
            return None
        try:
            size = os.path.getsize(path)
        except OSError:
            return None
        if size < 200:
            return None
        try:
            with open(path, "rb") as f:
                f.seek(max(0, size - tail_bytes))
                buf = f.read().decode("utf-8", "ignore")
        except OSError:
            return None
        chunks = buf.split("header {")
        return chunks[-2] if len(chunks) >= 2 else None

    def latest_full(self):
        """返回 (sim_t, body_z, rim_min, fold_deg)。

        fold_deg 由 link9 / link10 的【实测】orientation 反推：
            rot_x_deg(q) = degrees(atan2(R[2,1], R[1,1]))
        与 001 的 touchdown_analyze.py:rot_x_deg 同一约定。

        为什么要实测角而不是 fold_profile() 的指令角：舵机有响应延迟，
        再加上梯形曲线的加减速段，0.70 s 的折展过程里两者最多差十几度。
        触发时序（gear / ext2）是按 above 判的，若记录混用指令角，
        事后就无法回答"触发那一刻机械臂真的到了多少度"。

        ⚠️ link9 / link10 是【镜像安装】：实测 +33.93 / -33.93。
        直接 np.mean 会抵消成 0（首版踩过），必须取绝对值后再平均。
        """
        base = self.latest()
        if base is None:
            return None
        ts, bz, rim = base
        ch = self._read_tail("pose", self._TAIL)
        if not ch:
            return (ts, bz, rim, float("nan"))
        degs = []
        for pm in re.finditer(r"\npose \{(.*?)\n\}", ch, re.S):
            blk = pm.group(1)
            nm = re.search(r'name:\s*"([^"]+)"', blk)
            if not nm or nm.group(1) not in ("link9", "link10"):
                continue
            s = re.search(r"orientation\s*\{(.*?)\}", blk, re.S)
            if not s:
                continue
            q = np.array([0.0, 0.0, 0.0, 1.0])
            for i, k in enumerate(("x", "y", "z", "w")):
                mm = re.search(k + r":\s*(-?[\d.eE+\-]+)", s.group(1))
                if mm:
                    q[i] = float(mm.group(1))
            R = _q2R(q)
            degs.append(math.degrees(math.atan2(R[2, 1], R[1, 1])))
        fold = float(np.mean([abs(d) for d in degs])) if degs else float("nan")
        return ts, bz, rim, fold

    def latest_prop(self):
        """返回 4 个桨的指令转速 (rad/s)；失败返回 None。

        数据源 /airground_0/command/prop_speed（MulticopterMotorModel 的
        actuator 指令），是"桨端输出"最贴近执行器的可观测量。

        ⚠️ 消息文本长这样（重复的标量字段，不是子消息）：
            header { stamp { sec: 39 nsec: 481000000 } }
            velocity: 0
            velocity: 0 ...
        首版按 velocity { data: ... } 解析，永远匹配不到（踩过）。
        """
        ch = self._read_tail("prop", 8000)
        if not ch:
            return None
        vals = [float(v) for v in re.findall(r"velocity:\s*(-?[\d.eE+\-]+)", ch)]
        return vals if vals else None

    def stop(self):
        for p in self.procs:
            p.terminate()
        for p in self.procs:
            try:
                p.wait(timeout=3)
            except subprocess.TimeoutExpired:
                p.kill()
        for f in self.files:
            f.close()
        return self.paths


class Link:
    def __init__(self):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.s.bind(("127.0.0.1", LOCAL))
        self.s.setblocking(False)
        self.mav = mav_common.MAVLink(None, srcSystem=255, srcComponent=0)
        self.mav.robust_parsing = True
        self.armed = None
        self.custom_mode = None
        self.x = self.y = self.z = float("nan")
        self.vn = self.ve = self.vd = float("nan")
        self.t0 = time.time()
        # 非 None 时每个 pump 周期发一条 MANUAL_CONTROL（pitch = 该值）。
        # 模块的 driveWheels() 只认 manual_control_setpoint，没摇杆输入它会输出 0，
        # 一接地（档位已啮合）就把轮子锁死 → 直接把 0.5 m/s 刹掉 25%。
        self.mc_fwd = None

    # ---------- 发送 ----------
    def send(self, msg):
        try:
            self.s.sendto(msg.pack(self.mav), ("127.0.0.1", PORT))
        except OSError:
            pass

    def cmd(self, c, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
        self.send(mav_common.MAVLink_command_long_message(
            1, 1, c, 0, p1, p2, p3, p4, p5, p6, p7))

    def set_vel(self, vn, ve, vd, yaw=0.0):
        boot_ms = int((time.time() - self.t0) * 1000) % (2 ** 32)
        # type_mask = 7(忽略位置) | 2048(忽略 yaw rate)，与 g3_px4_mpc 一致
        self.send(mav_common.MAVLink_set_position_target_local_ned_message(
            boot_ms, 1, 1, mav_common.MAV_FRAME_LOCAL_NED, 7 | 2048,
            0.0, 0.0, 0.0, vn, ve, vd, 0.0, 0.0, 0.0, yaw, 0.0))

    # ---------- 接收 ----------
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
                    self.x, self.y, self.z = m.x, m.y, m.z
                    self.vn, self.ve, self.vd = m.vx, m.vy, m.vz

    def pump(self, secs, vn=None, ve=None, vd=None, yaw=0.0, hb=True):
        t_end = time.time() + secs
        while time.time() < t_end:
            if hb:
                self.send(mav_common.MAVLink_heartbeat_message(6, 8, 0, 0, 0, 3))
            if self.mc_fwd is not None:
                # 模块的 driveWheels() 只认 manual_control_setpoint；
                # 没摇杆输入时它会输出 0，一接地就把轮子锁死刹车。
                #
                # ⚠️⚠️ z（油门）必须发 500，不能发 0 ⚠️⚠️
                #   MAVLink MANUAL_CONTROL 的 z ∈ [0,1000]，PX4 映射成
                #   throttle ∈ [-1,+1]（z=0 → 油门全收 = -1）。
                #   模块算的是 fwd = clamp(pitch + throttle)：
                #       z=0   → fwd = 0.50 + (-1.0) = -0.50  →
                #               扣死区后 -0.584 → v_sp = 1.2×(-0.584) = **-0.70**
                #               也就是车**倒着开**（实测 ATDBG v_sp=-0.700）
                #       z=500 → fwd = +0.42 → v_sp = **+0.50** ✅ 与 --speed 同号
                self.send(mav_common.MAVLink_manual_control_message(
                    1, int(self.mc_fwd * 1000), 0, 500, 0, 0))
            if vn is not None:
                self.set_vel(vn, ve, vd, yaw)
            self.drain()
            time.sleep(0.02)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--speed", type=float, default=0.5)
    ap.add_argument("--descent", type=float, default=0.15)
    ap.add_argument("--height", type=float, default=2.0)
    ap.add_argument("--switch-h", type=float, default=-1.0,
                    help="切 ext2 的距地高度 (m)。**负值 = 自动**："
                         "AT_CUT_H + switch_lead × 实测下降率")
    ap.add_argument("--switch-lead", type=float, default=0.25,
                    help="自动模式下，切 ext2 到断桨之间预留的桨阶段时长 (s)")
    ap.add_argument("--gear-h", type=float, default=-1.0,
                    help="发档位命令（187）的距地高度 (m)。**负值 = 自动**："
                         "AT_CUT_H + gear_travel × 实测下降率（让行程正好在断桨高度结束）")
    ap.add_argument("--gear-travel", type=float, default=1.0,
                    help="档位舵机行程 (s)")
    ap.add_argument("--cut-h", type=float, default=0.05, help="模块 AT_CUT_H（仅用于判读）")
    ap.add_argument("--wheel-h", type=float, default=0.02, help="模块 AT_WHEEL_H（仅用于判读）")
    ap.add_argument("--mc-fwd", type=float, default=0.504,
                    help="发 MANUAL_CONTROL 的 pitch 值。给 0.504 可让模块算出 0.5 m/s"
                         "（AT_MAX_SPEED=1.2、AT_STICK_DZ=0.15）")
    ap.add_argument("--fold-deg", type=float, default=34.0,
                    help="第 9 路摆臂工作角（度）。34° = 实测最好的地面工作点。"
                         "传负值可禁止发摆臂指令（复现旧的错误基线）")
    ap.add_argument("--fold-h", type=float, default=1.2,
                    help="发摆臂指令的距地高度 (m)。> 起飞高度则相当于悬停时就折展")
    ap.add_argument("--fold-s", type=float, default=0.70,
                    help="摆臂 0→fold-deg 的总用时 (s)。真机空载 0.14 s/60° + 1:5 涡杆"
                         "→ ~86 °/s，34° 需 0.40 s；带载再慢一些，0.6~0.8 s 合理")
    ap.add_argument("--fold-shape", choices=("trap", "ramp", "step"), default="trap",
                    help="trap=梯形速度（慢-快-慢，默认）；ramp=匀速；step=阶跃（旧基线）")
    ap.add_argument("--fold-descent", type=float, default=0.0,
                    help="**【折展期间】的下降率 m/s**，默认 0 = 与普通下降段相同。"
                         "历史：折展曾因 IMU 250 Hz 采样与 1 ms 物理步长混叠而读出错"
                         "速度，导致 +1.5 m 反升，当时用 0.26 去抵消；把 imu_sensor 的"
                         "update_rate 提到 1000 Hz 后反升消失，不需要再额外下降")
    ap.add_argument("--fold-acc", type=float, default=0.25,
                    help="梯形曲线单侧加速时间占比；0.25 → 加速 25%% / 巡航 50%% / 减速 25%%")
    ap.add_argument("--fold-quant", type=float, default=0.0,
                    help="折展指令的量化阈值（度）。0 = 每帧都发；旧行为是 0.5"
                         "（只在角度变化 ≥0.5° 时才发，会把指令变成阶梯）")
    ap.add_argument("--record-dir", default="/tmp/td_rec",
                    help="Gazebo 话题录制目录（pose.txt / prop.txt）")
    ap.add_argument("--px4-log", default="",
                    help="PX4 stdout 日志路径（用来抓 phase 行 / ATDBG）。空则不分析")
    args = ap.parse_args()

    link = Link()
    log = []

    try:
        # ⓪ 等 SITL 就绪（模型 spawn + EKF 收敛），否则 z 是 nan
        t_wait = time.time()
        while time.time() - t_wait < 40.0:
            link.pump(0.2)
            if link.z is not None and abs(link.z) < 1.0 and link.armed is not None:
                break
        else:
            print("SITL 40 s 内未就绪，退出。")
            return 1

        link.pump(1.0)
        z_ground = link.z
        print(f"地面 z = {z_ground:.3f} m（EKF 本地原点）")

        # ① Takeoff
        link.cmd(176, 1.0, PX4_CUSTOM_MAIN_AUTO, 2.0)   # AUTO.TAKEOFF
        link.pump(1.0)
        link.cmd(400, 1.0)                              # ARM
        link.pump(1.5)
        print(f"armed = {link.armed}")
        link.pump(8.0)
        print(f"起飞后 z = {link.z:.3f} m")

        # 实测：同一次 SITL 里跑第二轮常常起不来（落地瞬时 disarm 后
        # AUTO.TAKEOFF 被拒），所以一旦没离地就直接退出，别产出垃圾数据。
        if link.z > -1.0:
            print("起飞失败（未离地），本实验需每次重启 SITL。")
            return 3

        # ② Offboard：先建立连续设定值流，再切模式
        # ⚠️ DO_SET_MODE 会被拒（实测偶发退回 POSCTL，此时设定值全被忽略、
        #    机器原地悬停不前飞），所以必须切开后回读 custom_mode 确认。
        def ensure_mode(main, sub, tag, tries=6):
            for k in range(tries):
                for _ in range(20):
                    link.set_vel(0.0, 0.0, 0.0)
                    link.pump(0.02, hb=False)
                link.cmd(176, 1.0, main, float(sub))
                link.pump(0.35, 0.0, 0.0, 0.0)
                cm = link.custom_mode or 0
                if (cm >> 16) & 0xFF == main and (cm >> 24) & 0xFF == sub:
                    print(f"{tag}: custom_mode=0x{cm:08x}  (第 {k + 1} 次尝试)")
                    return True
                print(f"  模式切到 {tag} 被拒（现 0x{cm:08x}），重试…")
            return False

        if not ensure_mode(PX4_CUSTOM_MAIN_OFFBOARD, 0, "Offboard"):
            print("无法进入 Offboard，退出。")
            return 4
        print(f"Offboard z={link.z:.3f}")

        # 开始录 Gazebo 话题（从“进 Offboard”开始，能覆盖整个折展 + 触地过程）
        rec = Recorder(args.record_dir).start()
        t_rec0 = time.time()
        print(f"录制开始 → {args.record_dir}")

        # ③ 加速到前飞速度（1 s 斜坡），再保持 1.5 s 让速度收敛
        steps = 50
        for k in range(steps + 1):
            v = args.speed * k / steps
            link.pump(0.02, v, 0.0, 0.0)
            log.append((time.time(), z_ground - link.z, link.vn, link.vd, link.custom_mode))
        link.pump(1.5, args.speed, 0.0, 0.0)
        print(f"前飞 {args.speed:.2f} m/s：实测 vn={link.vn:.3f}")

        # ④ 边前飞边下降
        #    先从下降段开始就给模块喂摇杆：实测没摇杆时 driveWheels() 输出 0，
        #    一接地（档位已啮合）就把轮子锁死 → 0.5 m/s 直接被刹掉 25%。
        link.mc_fwd = args.mc_fwd

        #    gear-h：发 187，档位舵机开始走 45°→135°（约 1 s），
        #            行程期间【桨仍然被驱动】，走完才切到轮。
        #    switch-h：切 ext2，模块接力（桨阶段是开环的，所以只能贴近地面切）。
        #
        # ⚠️ 不能把这两个高度写死！折展到 34° 后 PX4 失去高度控制（CA_ROTOR* 是
        #    写死常量，不知道摆臂转了），实测下降率从 0.15 掉到 0.08 m/s。
        #    固定 gear_h=0.20 会让档位行程在 0.11 m 才走完 —— 桨比模块还早被切掉，
        #    从 0.11 m 自由落体到地（实测 vd 冲到 3.5 m/s）。
        #    正确关系：让行程【结束】在 AT_CUT_H 附近，所以 gear_h = CUT_H + travel×vd。
        #    同理 switch_h = CUT_H + lead×vd（lead 是模块桨阶段的时长预算）。
        #    ⚠️ vd 必须用【真值斜率】：EKF 的 vd 在折展后实测飙到 3.7 m/s（不可能），
        #    用它算门限会把行程结束高度算歪。
        hist = []
        vd_filt = abs(args.descent)

        def auto_gear_h(vd):
            return min(0.60, args.cut_h + args.gear_travel * max(vd, 0.03))

        def auto_switch_h(vd):
            return min(0.50, args.cut_h + args.switch_lead * max(vd, 0.03))

        switched = False
        gear_sent = False
        fold_sent = False
        fold_done = (args.fold_deg < 0.0)   # 不发折展时不用等它
        fold_last_deg = -1.0
        t_switch = z_switch = vn_switch = None
        t_gear = z_gear = vn_gear = None
        t_fold = z_fold = vn_fold = None
        gear_h_used = switch_h_used = None
        deadline = time.time() + 60.0

        while time.time() < deadline:
            # 折展那 0.7 s 用单独的下降率：实测折展会产生 ≈+0.6 m 的高度抬升，
            # 用 0.26 m/s 下降正好抵消（见 experiments/006-descent-fold）。
            vd_cmd = (args.fold_descent if (fold_sent and not fold_done)
                      else args.descent)
            link.pump(0.02, args.speed, 0.0, vd_cmd)
            # 高度一律用 Gazebo 真值的最低轮缘间隙（地面 = 0），EKF 这里不可信
            lat = rec.latest()
            above = lat[2] if (lat is not None and lat[2] == lat[2]) else (z_ground - link.z)
            hist.append((time.time(), above))
            while len(hist) > 2 and time.time() - hist[0][0] > 0.40:
                hist.pop(0)
            log.append((time.time(), above, link.vn, link.vd, link.custom_mode))

            # 第 9 路摆臂（param7=1）。必须早于档位，且在离地还有余量时做，
            # 这样才能把“构型问题”和“控制问题”分开。
            #
            # ⚠️ 必须发【斜坡】而不是阶跃：model.sdf 里的 JointPositionController
            #    是纯位置 PID，没有速率参数，阶跃下 0→34° 实测只要 289 ms
            #    （峰值 177 °/s），而真机 0.14 s/60° 空载 + 1:5 涡杆 只有 ~86 °/s。
            if (not fold_sent) and (args.fold_deg >= 0.0) and (above <= args.fold_h):
                t_fold = time.time()
                z_fold = above
                vn_fold = link.vn
                fold_sent = True
                fold_last_deg = -1.0
                if args.fold_shape == "step":
                    link.cmd(187, args.fold_deg / 26.0 - 1.0, 0, 0, 0, 0, 0, 1.0)
                    fold_done = True
                    print(f"\n◆ 折展 t={t_fold - link.t0:.2f}s  above={z_fold:.3f} m  "
                          f"→ {args.fold_deg:.1f}°（阶跃，无斜坡）")
                else:
                    if args.fold_shape == "trap":
                        ta = args.fold_acc * args.fold_s
                        vpk = (args.fold_deg / (args.fold_s - ta)
                               if args.fold_s > ta else float("nan"))
                        detail = (f"梯形：加速 {ta * 1000:.0f} ms → 巡航 "
                                  f"{(args.fold_s - 2 * ta) * 1000:.0f} ms @ {vpk:.1f} °/s"
                                  f" → 减速 {ta * 1000:.0f} ms")
                    else:
                        detail = f"匀速 {args.fold_deg / args.fold_s:.1f} °/s"
                    print(f"\n◆ 折展 t={t_fold - link.t0:.2f}s  above={z_fold:.3f} m  "
                          f"→ {args.fold_deg:.1f}°，总时长 {args.fold_s:.2f} s（{detail}）")

            # 曲线推进：每帧都发（--fold-quant 0，默认）；旧行为是只在角度变化
            # ≥ 0.5° 时才发（--fold-quant 0.5），会把指令变成阶梯。
            if fold_sent and (not fold_done):
                deg = fold_profile(time.time() - t_fold, args.fold_deg,
                                   args.fold_s, args.fold_acc, args.fold_shape)
                if (deg - fold_last_deg) >= args.fold_quant or deg >= args.fold_deg:
                    link.cmd(187, deg / 26.0 - 1.0, 0, 0, 0, 0, 0, 1.0)
                    fold_last_deg = deg
                if deg >= args.fold_deg:
                    fold_done = True

            # 自适应高度门限（用真值斜率）。
            # --gear-h / --switch-h 传负值即开启自动；传正值则固定（旧行为）。
            if len(hist) >= 3:
                t0h, a0h = hist[0]
                t1h, a1h = hist[-1]
                if t1h - t0h > 0.15:
                    vd_filt = max(0.02, min(0.60, (a0h - a1h) / (t1h - t0h)))
            gear_h_used = (args.gear_h if args.gear_h is not None and args.gear_h >= 0
                           else auto_gear_h(vd_filt))
            switch_h_used = (args.switch_h if args.switch_h is not None and args.switch_h >= 0
                             else auto_switch_h(vd_filt))

            if (not gear_sent) and fold_done and (above <= gear_h_used):
                # 档位 → 地面（135°）。mux 按【行程中的实际角】判模式，
                # 所以这 1 s 里桨照常工作，不会当场掉推力。
                # 必须等 fold_done：否则轮子在摆臂还在转的时候就啃地。
                link.cmd(187, 1.0, 0, 0, 0, 0, 0, 2.0)
                t_gear = time.time()
                z_gear = above
                vn_gear = link.vn
                gear_sent = True
                print(f"\n☆ 切档 t={t_gear - link.t0:.2f}s  above={z_gear:.3f} m  "
                      f"vn={vn_gear:.3f}  vd_filt={vd_filt:.3f}  "
                      f"(门限 {gear_h_used:.3f} m，行程 {args.gear_travel:.1f} s → "
                      f"约在 {z_gear - args.gear_travel * vd_filt:+.3f} m 啮合)")

            if (not switched) and (above <= switch_h_used):
                t_switch = time.time()
                z_switch = above
                vn_switch = link.vn
                # DO_SET_MODE: CUSTOM / AUTO(4) / EXTERNAL1(11)
                link.cmd(176, 1.0, PX4_CUSTOM_MAIN_AUTO, float(PX4_CUSTOM_SUB_EXTERNAL1))
                switched = True
                print(f"★ 切 ext2 t={t_switch - link.t0:.2f}s  above={z_switch:.3f} m  "
                      f"vn={vn_switch:.3f}  (门限 {switch_h_used:.3f} m，"
                      f"模块在 {args.cut_h:.3f} m 断桨)")

            # 触地就立即退出：落地判定会让 PX4 强制退出 ext2
            if switched and (above <= 0.005):
                break

        # ⑤ 结果
        if t_gear is None or t_switch is None:
            print("\n=== 结果 ===")
            print(f"未完成时序：gear={t_gear}  switch={t_switch}（看上面的帧日志）")
            for (t, above, vn, vd, cm) in log[-20:]:
                print(f"  {t - link.t0:7.3f}  {above:7.3f}  {vn:7.3f}  {vd:7.3f}  0x{cm:08x}")
            return 2

        print("\n=== 结果 ===")
        print(f"切档(187)    : above={z_gear:.3f} m  vn={vn_gear:.3f} m/s"
              f"（行程 {args.gear_travel:.1f} s → 约在 {z_gear - args.gear_travel * args.descent:.3f} m 啮合）")
        print(f"切 ext2      : above={z_switch:.3f} m  vn={vn_switch:.3f} m/s")
        print(f"期望相变点    : 断桨 {args.cut_h:.3f} m / 接轮 {args.wheel_h:.3f} m"
              f"（按高度，与下降率无关）")

        if t_switch:
            def first_below(h, t_from):
                for row in log:
                    if row[0] >= t_from and row[1] <= h:
                        return row
                return None

            for name, h in (("断桨点", args.cut_h), ("接轮点", args.wheel_h)):
                row = first_below(h, t_switch)
                if row:
                    t, above, vn, vd, cm = row
                    print(f"{name}        : +{t - t_switch:.3f} s  above={above:.3f}  "
                          f"vn={vn:.3f}  vd={vd:.3f}")
                else:
                    print(f"{name}        : 未到达")

            contact = first_below(0.01, t_switch)

            if contact:
                t_c, a_c, vn_c, vd_c, cm_c = contact
                print(f"触地          : +{t_c - t_switch:.3f} s  above={a_c:.3f} m  "
                      f"vn={vn_c:.3f}  vd={vd_c:.3f}  custom_mode=0x{cm_c:08x}")
                print(f"触地前飞掉速  : {vn_switch - vn_c:+.3f} m/s  "
                      f"({100.0 * (vn_switch - vn_c) / vn_switch:+.1f}%)")
                print(f"触地垂直速度  : {vd_c:.3f} m/s  (设计值 {math.sqrt(2 * 9.81 * 0.05):.3f} @ 0.05 m)")
            else:
                print("触地          : 未检测到（看 PX4 控制台 phase 日志）")
        else:
            print("切 ext2      : 未发生（下降段超时）")

        print("\n最近 20 帧（t_rel / above / vn / vd / custom_mode）：")
        for (t, above, vn, vd, cm) in log[-20:]:
            print(f"  {t - link.t0:7.3f}  {above:7.3f}  {vn:7.3f}  {vd:7.3f}  0x{cm:08x}")

    finally:
        try:
            rec.stop()
        except NameError:
            pass

        # 元数据无条件保存（包括“未完成时序”的失败运行）——
        # 否则分析器拿不到 t_fold/折展曲线参数，白跑一次。
        try:
            meta = dict(speed=args.speed, descent=args.descent, height=args.height,
                        fold_deg=args.fold_deg, fold_h=args.fold_h,
                        fold_s=args.fold_s, fold_shape=args.fold_shape,
                        fold_acc=args.fold_acc,
                        gear_h=(gear_h_used if gear_sent else args.gear_h),
                        switch_h=(switch_h_used if switched else args.switch_h),
                        gear_h_arg=args.gear_h, switch_h_arg=args.switch_h,
                        switch_lead=args.switch_lead,
                        fold_descent=args.fold_descent,
                        cut_h=args.cut_h, wheel_h=args.wheel_h,
                        z_ground=z_ground,
                        t_fold=(t_fold - link.t0) if t_fold else None,
                        z_fold=z_fold, vn_fold=vn_fold,
                        t_gear=(t_gear - link.t0) if t_gear else None,
                        z_gear=z_gear,
                        t_switch=(t_switch - link.t0) if t_switch else None,
                        z_switch=z_switch,
                        t_rec0=(t_rec0 - link.t0),
                        px4_log=args.px4_log)
            with open(os.path.join(args.record_dir, "meta.json"), "w") as f:
                json.dump(meta, f, indent=2, ensure_ascii=False)
            print(f"\n录制已保存 → {args.record_dir}（pose.txt / prop.txt / meta.json）")
        except NameError:
            pass

        # 落地后 PX4 会判定 landing 并强制退出 ext2，control_allocator 重新接管，
        # 残余的 Offboard 设定值会把机器重新拉起。所以已在地面时立即上锁。
        try:
            near_ground = link.armed and (abs(link.z - z_ground) < 0.15)
        except NameError:
            near_ground = False

        if near_ground:
            link.cmd(400, 0.0)
            link.pump(0.8)
            print("已在地面 → 直接上锁。")

        else:
            # 半路失败：保守收尾，先稳住再降落
            link.cmd(176, 1.0, PX4_CUSTOM_MAIN_POSCTL, 0.0)
            link.pump(0.5)
            link.cmd(176, 1.0, PX4_CUSTOM_MAIN_AUTO, 6.0)   # AUTO.LAND
            link.pump(6.0)
            link.cmd(400, 0.0)
            link.pump(1.0)
            print("已切 Position → AUTO.LAND → 上锁。")


if __name__ == "__main__":
    sys.exit(main())
