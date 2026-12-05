#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
px4_track.py —— Stage 3b：把 SRP 轨迹真正喂给 PX4 Offboard 并量跟踪误差

与 `srp_bridge.py` 的分工：
  srp_bridge  只做"轨迹 → 指令流"（纯离线，可反复验收）
  px4_track   负责起 SITL、解锁起飞、切 Offboard、按 10 Hz 发指令、记录误差

三个关键设计决定：

① **接管点对齐**（不是世界原点对齐）
   轨迹的首帧映射到"切 Offboard 那一刻的机体位置"。这样轨迹的形状原样复现，
   只是整体平移到当前悬停点。若对齐世界原点，轨迹首帧（SRP 世界地面 z=0.095）
   会命令 PX4 朝地面钻。相对时间也就自然从接管时刻计。

② **位置+速度+加速度+yaw 前馈**（type_mask=2048 = 只忽略 yaw_rate）
   我们的轨迹 C² 连续，加速度可以直接当前馈用。
   ⚠️ **绝不能同时设 force(512) 忽略位**：PX4 `mavlink_receiver.cpp` 里有
   `if (ocm.acceleration && (type_mask & POSITION_TARGET_TYPEMASK_FORCE_SET)) return;`
   ——「发了加速度」+「设了 FORCE_SET 位」被判为非法组合，**整帧 setpoint 被丢弃**。
   实测 mask=2560（af 恒为 0 也一样）3 s 掉高 1.09 m；改成 2048 后水平峰值误差
   0.205 → 0.081 m，证明前馈本身是有效的。

③ **10 Hz 按行时间戳发**
   PX4 Offboard 要求 setpoint 流 ≥2 Hz，否则退出。10 Hz 与轨迹分辨率一致。

安全：一旦水平跟踪误差超过阈值并持续超时，立即中止并切回 POSCTL。
"""
from __future__ import annotations

import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
# 复用已跑通的 MAVLink 后端（心跳/收包/模式切换都在里面）
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "002-ground-drive"))

from drive_controller import MavBackend  # noqa: E402

# PX4 主模式
M_MAIN_AUTO = 4
M_MAIN_POSCTL = 3
M_MAIN_OFFBOARD = 6
M_SUB_TAKEOFF = 2
# 自定义子模式：AUTO.EXTERNAL1 —— 地面驱动模块在这个模式下才认指令
M_SUB_EXTERNAL1 = 11

# type_mask：**只**忽略 yaw_rate(2048) → 用 位置+速度+加速度+yaw
# ⚠️ 不要加 512(FORCE_SET)：会和加速度组合触发 PX4 的非法组合判定，整帧丢包
TYPE_MASK_POS_VEL_ACC_YAW = 2048                      # = 2048
# 忽略 force + yaw_rate + 加速度(64|128|256) → 位置+速度+yaw（无前馈，安全兜底）
TYPE_MASK_POS_VEL_YAW = 512 | 2048 | 64 | 128 | 256   # = 3008
# 忽略 force + yaw + 位置 + 加速度 → 只有速度+yaw_rate（P3 已验证的那一档）
TYPE_MASK_VEL_YAW_RATE = 1991

import re as _re

_TRUTH_FILE = "/tmp/pose_stream.txt"


def _truth_pose():
    """从后台 `gz topic -e` 流里读 Gazebo 真值，零额外开销。

    为什么要它：`gz_pose_enu()` 每次起子进程约 80 ms，进不了闭环。但
    **EKF 的 d 会跳变**（记忆里已记录触地时垂直速度飙到 3.7 m/s 的实例），
    只靠 EKF 分不清「飞机飞得差」还是「EKF 读数差」。
    起流（宿主）：
        GZ_PARTITION=fold gz topic -e -t /world/<w>/pose/info > /tmp/pose_stream.txt &
    本函数只读该文件尾部 8 KB，取最后一个 airground_* 的 position。
    """
    try:
        with open(_TRUTH_FILE, "rb") as f:
            f.seek(0, 2)
            sz = f.tell()
            f.seek(max(0, sz - 8192))
            txt = f.read().decode("utf-8", "ignore")
    except Exception:                                            # noqa: BLE001
        return None
    i = txt.rfind('name: "airground')
    if i < 0:
        return None
    m = _re.search(r"position\s*\{(.*?)\}", txt[i:], _re.S)
    if not m:
        return None
    d = dict(_re.findall(r"(\w+):\s*(-?[\d.eE+-]+)", m.group(1)))
    try:
        return float(d["x"]), float(d["y"]), float(d["z"])
    except Exception:                                            # noqa: BLE001
        return None


CMD_ARM = 400
CMD_SET_MODE = 176


def wrap_pi(a: float) -> float:
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def fold_profile(t: float, total_deg: float, T: float,
                 acc_ratio: float = 0.25, shape: str = "trap") -> float:
    """摆臂目标角随时间的曲线（照抄 `001-touchdown/fold_touchdown_test.py`）。

    shape="trap" — 梯形速度：加速 → 匀速巡航 → 减速（慢-快-慢）
        真舵机带位置环、有过流/限速时就是这种响应：误差大→满速，
        快到位→回退，中间段恒速。比线性斜坡真实得多。

    ⚠️ 为什么不直接用阶跃：`model.sdf` 的 JointPositionController 是纯位置
       PID、没有速率参数，阶跃 0→34° 实测只要 **289 ms（峰值 177 °/s）**，
       而真机 1:5 涡杆只有 ~86 °/s。斜坡是爲了让仿真与真机同量级。
    """
    if shape == "step" or T <= 0:
        return float(total_deg)
    if shape == "ramp":
        return min(total_deg, total_deg * t / max(T, 1e-6))
    ta = max(1e-6, acc_ratio * T)
    if 2.0 * ta >= T:              # 参数不合理时退化成三角形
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


def ensure_mode(mav, main: int, sub: int, tag: str, tries: int = 6) -> bool:
    """切模式并**读回确认**——DO_SET_MODE 可能被静默拒绝

    ⚠️ 两个坑：
    ① PX4 的 custom_mode 布局是 **main 在 bit16-23、sub 在 bit24-31**。
       我第一次写成 `(sub<<24)|main`，比对值永远不相等，导致每次切模式都被
       误判成"被拒"（实测读到 0x04040000 = main 4 / sub 4 却报失败）。
    ② 切模式期间必须**持续发 setpoint**：从 Offboard 切出时若停发，PX4 会
       先退出 Offboard 再拒绝切换。所以这里照抄 air_ground_mission 的做法，
       在等待期间一直发零速度。
    """
    for k in range(tries):
        # 预热：PX4 切进/切出 Offboard 要求 setpoint 流是"新鲜的"（丢失超时 0.5 s），
        # 所以这里先以 100 Hz 发 1 s 零速度，再发切换命令，切换后继续发。
        for _ in range(100):
            mav.set_vel_ned(0.0, 0.0, 0.0)
            mav.poll()
            time.sleep(0.01)
        mav.cmd(CMD_SET_MODE, 1.0, float(main), float(sub))
        t_end = time.time() + 0.35
        while time.time() < t_end:
            mav.set_vel_ned(0.0, 0.0, 0.0)
            mav.poll()
            time.sleep(0.02)
        cm = mav.custom_mode or 0
        if ((cm >> 16) & 0xFF) == main and ((cm >> 24) & 0xFF) == sub:
            print(f"  {tag}: custom_mode=0x{cm:08x}（第 {k + 1} 次）")
            return True
        print(f"  {tag} 被拒（现 0x{cm:08x}），重试…")
    return False


class Px4Tracker:
    """在 PX4 上执行一条 NED 指令流并记录跟踪误差"""

    def __init__(self, port: int, local: int, type_mask: int = TYPE_MASK_POS_VEL_YAW,
                 mav=None):
        # `mav` 非 None 时复用已有连接（全链路演示需要地面与飞行段共用
        # **同一个** MavBackend：PX4 是 UDP 服务器，只向最后一个源端口发遥测，
        # 开两个 socket 会有一个收不到数据）。
        self.mav = mav if mav is not None else MavBackend(port=port, local=local)
        self.mav.mc_fwd = None          # 默认不发 MANUAL_CONTROL（P3 的教训）
        self.type_mask = int(type_mask)
        self.p0_ned = None              # 接管点（NED）
        self.yaw_offset = 0.0           # 接管时的偏航偏置（见 track()）
        self.log = []                   # 每拍的 (t, cmd, act, ...)
        self.aborted = None
        self.pre_hover = None           # 悬停自检结果
        self.fold_result = None         # 折展结果（见 fold_arm）

    # ---------------------------------------------------------- 基础
    def altitude(self) -> float:
        return -self.mav.d

    def wait_ready(self, timeout: float) -> bool:
        return self.mav.wait_ready(timeout=timeout)

    def stream_interval(self):
        self.mav.set_msg_interval(32, 50)     # LOCAL_POSITION_NED
        self.mav.set_msg_interval(30, 50)     # ATTITUDE

    # ---------------------------------------------------------- 起飞
    def takeoff(self, alt: float, timeout: float = 30.0):
        mav = self.mav
        mav.pump(0.5)
        print(f"  解锁前 NED=({mav.n:+.2f},{mav.e:+.2f}) alt={self.altitude():.2f} m")
        if not ensure_mode(mav, M_MAIN_AUTO, M_SUB_TAKEOFF, "AUTO.TAKEOFF"):
            raise RuntimeError("无法进入 AUTO.TAKEOFF")
        # ARM 必须重试：commander 的健康检查会稍晚才通过
        for k in range(1, 13):
            mav.cmd(CMD_ARM, 1.0)
            mav.pump(1.0)
            if mav.armed:
                if k > 1:
                    print(f"  解锁成功（第 {k} 次尝试）")
                break
        else:
            raise RuntimeError("解锁失败（连续 12 次被拒，检查 EKF/健康状态）")

        t0 = time.time()
        while time.time() - t0 < timeout:
            mav.poll()
            if self.altitude() > 0.85 * alt:
                print(f"  到达 {self.altitude():.2f} m")
                return
            time.sleep(0.05)
        raise RuntimeError(f"起飞超时（alt={self.altitude():.2f}, "
                           f"armed={mav.armed}, mode=0x{(mav.custom_mode or 0):08x}）")

    def switch_offboard(self):
        if not ensure_mode(self.mav, M_MAIN_OFFBOARD, 0, "Offboard"):
            raise RuntimeError("无法进入 Offboard")
        print(f"  已切 Offboard，接管点 NED=({self.mav.n:+.3f},"
              f"{self.mav.e:+.3f},{self.mav.d:+.3f})")

    # ---------------------------------------------------------- 折展（第 9 路摆臂）
    def goto_abs(self, tgt_x, tgt_y, alt=None, yaw=None,
                 tol: float = 0.10, timeout: float = 25.0, vmax: float = 0.6):
        """Offboard 位置保持飞到**绝对**坐标（PX4 local NED，相对解锁点）。

        为什么需要它：`track()` 是**把轨迹平移到接管点**执行的
        （`cmd_p = p0 + (row.p_ned − rows[0].p_ned)`）。这在单段演示里没问题，
        但多段任务里必须先把飞机送到这一段的**规划起点**再开始跟，
        否则整段轨迹会被平移到一个可能撞障碍的地方。
        2026-12-05 实测：`full_chain` 把 plan_land 平移后，落点落进了
        `flight_barrier`（x∈[2.4,2.8]，高 0.7 m），最后一段擦着墙下去
        （t=4.02 s 水平误差 0.368 m、高度 0.48 m）。
        """
        mav = self.mav
        yaw_cmd = float(mav.psi) if yaw is None else float(yaw)
        alt = self.altitude() if alt is None else float(alt)
        print(f"  飞向绝对起点 ({tgt_x:+.2f},{tgt_y:+.2f}) alt={alt:.2f} m")
        t0 = time.time()
        d = float("nan")
        while time.time() - t0 < timeout:
            mav.poll()
            err = np.array([float(tgt_x) - float(mav.n),
                            float(tgt_y) - float(mav.e)])
            d = float(np.linalg.norm(err))
            # ★ 高度也必须到位再返回。
            #   原版只看水平误差：`take_alt = p_start[2] + 0.3` 让飞机先爬到
            #   1.8 m，而轨迹起点是 1.5 m；由于水平本来就在目标点（误差 0.06 m），
            #   函数 **0.0 s 就返回**，飞机带着 0.29 m 的高度偏差进入 track()。
            #   2026-12-06 实测后果：高度环与水平环互相拖累，水平误差从
            #   0.001 m 滚到 0.907 m，21.05 s 的轨迹 12.58 s 就触地。
            alt_err = abs(self.altitude() - alt)
            if d < tol and alt_err < 0.10:
                print(f"  到达起点，剩余误差 {d:.3f} m / 高度差 "
                      f"{alt_err:.3f} m（{time.time() - t0:.1f} s）")
                return True
            v = np.clip(1.5 * err, -vmax, vmax)
            p = np.array([float(tgt_x), float(tgt_y), -alt])
            # ⚠️ send_setpoint 要求三项速度（vz=0）；只给两项会 IndexError
            self.send_setpoint(p, np.array([v[0], v[1], 0.0]),
                               np.zeros(3), yaw_cmd)
            time.sleep(0.02)
        print(f"  ⚠️ 飞向起点超时，剩余 {d:.3f} m")
        return False

    def fold_arm(self, deg: float = 34.0, from_deg: float = 0.0,
                 ramp_s: float = 0.7, hold_s: float = 3.5) -> dict:
        """把第 9 路摆臂（`187 param7=1`）斜坡折到 deg 度，并等它稳定。

        为什么必须在进近之前折好
        ------------------------
        34° 是地面工作角：轮子相对机身比桨位（0°）低 4.3 cm，机身站立
        高度整体抬高，SRP 的 `ground_z = 0.095` 就是按这个构型标的。
        2026-12-05 实测（`arm_steer_ab.py`）：
            摆臂 0°  → +3.12 °/s（位移 0.041 m）
            摆臂 34° → +29.85 °/s（位移 0.024 m）  ← 9.57 倍
        009 之前的地面段只发了 `187 param7=2`（档位），**漏了 param7=1**，
        摆臂一直停在 0°（airframe 的 `SIM_GZ_SV_DIS1 = 0`），
        于是把 34° 的 30 °/s 白白丢成了 3 °/s。

        ⚠️ 必须发**斜坡**而不是阶跃：`model.sdf` 的 JointPositionController
           是纯位置 PID，没有速率参数，阶跃 0→34° 实测只要 289 ms
           （峰值 177 °/s），而真机 1:5 涡杆只有 ~86 °/s。
        ⚠️ 折展会让 4 个桨倾斜 34°，垂直推力掉 1−cos34° ≈ 17%，PX4 速度环
           滞后会产生 ≈+0.2 m/s 的上升偏置（006 实测：悬停折展会爬 ~1 m）。
           所以折完要留 hold_s 让它自己稳住，再做悬停自检 / 进近。
        """
        mav = self.mav
        h0 = self.altitude()
        p0 = (float(mav.n), float(mav.e))
        # ⚠️ 折展必须用**位置保持**，不能用速度保持（set_vel_ned 0）：
        #    桨倾斜 34° 会产生持续横向推力，速度环只扣「速度为 0」不管位置，
        #    实测（2026-12-05，障碍世界）水平漂移达 **0.738 m**；
        #    而位置环会真的去抵这个力。
        p_hold = np.array([float(mav.n), float(mav.e), float(mav.d)])
        yaw_hold = float(mav.psi)
        print(f"  折展：摆臂 {from_deg:.0f}° → {deg:.0f}°（{ramp_s:.2f} s 斜坡，"
              f"187 param7=1），当前 alt={h0:.2f} m（位置保持）")

        n_steps = max(1, int(round(ramp_s / 0.05)))
        for i in range(1, n_steps + 1):
            a_deg = from_deg + (deg - from_deg) * i / n_steps
            mav.cmd(187, a_deg / 26.0 - 1.0, 0, 0, 0, 0, 0, 1.0)   # 摆臂
            self.send_setpoint(p_hold, np.zeros(3), np.zeros(3), yaw_hold)
            mav.poll()
            time.sleep(ramp_s / n_steps)

        # 锁存 + 等扰动衰减（187 本身无超时，重发只是保险）
        t_end = time.time() + max(hold_s, 1.0)
        while time.time() < t_end:
            mav.cmd(187, deg / 26.0 - 1.0, 0, 0, 0, 0, 0, 1.0)
            self.send_setpoint(p_hold, np.zeros(3), np.zeros(3), yaw_hold)
            mav.poll()
            time.sleep(0.1)

        h1 = self.altitude()
        drift = math.hypot(float(mav.n) - p0[0], float(mav.e) - p0[1])
        self.fold_result = {"deg": deg, "ramp_s": ramp_s,
                            "alt_before": h0, "alt_after": h1,
                            "alt_rise": h1 - h0, "xy_drift": drift}
        print(f"  折展完成：alt {h0:.2f} → {h1:.2f} m（{h1 - h0:+.2f} m），"
              f"水平漂移 {drift:.3f} m")
        return self.fold_result

    # ---------------------------------------------------------- 流式跟踪
    def send_setpoint(self, p, v, a, yaw, yaw_rate=0.0):
        """按 self.type_mask 发 setpoint。⚠️ 只有含位置位时才发 p，只含速度位时才发 v。"""
        m = self.type_mask
        use_p = (m & 0x07) != 0x07          # x/y/z 至少一个不忽略
        use_v = (m & 0x38) != 0x38          # vx/vy/vz 至少一个不忽略
        boot_ms = int((time.time() - self.mav.t0) * 1000) % (2 ** 32)
        from pymavlink.dialects.v20 import common as mc
        self.mav.send_msg(mc.MAVLink_set_position_target_local_ned_message(
            boot_ms, 1, 1, 1, m,
            float(p[0]) if use_p else 0.0,
            float(p[1]) if use_p else 0.0,
            float(p[2]) if use_p else 0.0,
            float(v[0]) if use_v else 0.0,
            float(v[1]) if use_v else 0.0,
            float(v[2]) if use_v else 0.0,
            float(a[0]) if not (m & 64) else 0.0,
            float(a[1]) if not (m & 128) else 0.0,
            float(a[2]) if not (m & 256) else 0.0,
            float(yaw) if not (m & 1024) else 0.0,
            float(yaw_rate) if not (m & 2048) else 0.0))

    def send_pos_vel_acc(self, p, v, a, yaw):
        self.send_setpoint(p, v, a, yaw)

    def hover_check(self, duration_s: float, tol_m: float) -> dict:
        """切 Offboard 后先单纯悬停，判断这个构型能不能保住高度。

        这是分离故障的关键一步：如果连“零速度悬停”都保不住，那问题在推力/构型/
        模式，跟轨迹跟踪无关。反之才轮到查 setpoint 类型。
        """
        mav = self.mav
        z0 = self.altitude()
        hs = []
        p_now = np.array([mav.n, mav.e, mav.d], dtype=float)
        t0 = time.time()
        while time.time() - t0 < duration_s:
            # ⚠️ 悬停必须用**与后续跟踪相同的 setpoint 类型**，否则没法定位问题：
            #    上一版悬停用速度环（1031）通过了，一切到位置环（2560）就掉高，
            #    但两者不同源，不能直接归因到“位置环坏了”。
            self.send_setpoint(p_now, np.zeros(3), np.zeros(3), float(mav.psi))
            mav.poll()
            hs.append(self.altitude())
            time.sleep(0.02)
        drift = max(hs) - min(hs) if hs else float("nan")
        res = {"duration_s": duration_s, "alt_start_m": round(z0, 4),
               "alt_end_m": round(hs[-1] if hs else float("nan"), 4),
               "drift_m": round(float(drift), 4), "tol_m": tol_m,
               "type_mask": self.type_mask, "ok": bool(drift <= tol_m)}
        print(f"  悬停自检（mask={self.type_mask}）：{duration_s:.1f}s 内高度漂移 "
              f"{drift:.3f} m（{hs[0]:.2f}→{hs[-1]:.2f} m，容差 {tol_m} m）"
              f" {'✅' if res['ok'] else '❌ 无法保高'}")
        self.pre_hover = res
        return res

    def track(self, rows, *, rate_hz: float, err_abort_m: float,
              abort_persist_s: float, max_duration_s: float | None = None,
              alt_mode: str = "hold_end", alt_origin: float | None = None,
              switch_lead_s: float | None = None,
              gear_travel_s: float | None = None,
              gear_alt_max_m: float = 0.60,
              land_vz_max_mps: float = 0.10,
              land_guard_h_m: float = 0.30,
              fold_deg: float | None = None,
              fold_alt_m: float = 1.20,
              fold_ramp_s: float = 0.70,
              fold_acc_s: float = 0.25,
              ground_alt: float = 0.03, touchdown_below_m: float = 0.04,
              hold_s: float = 10.0):
        """按行时间戳把指令流发出去，同时记录"指令 vs 实际"。

        两个接管点对齐：
          位置：cmd = p0 + (row.p_ned - rows[0].p_ned)
          偏航：cmd_yaw = row.yaw + Δyaw，Δyaw = 接管时机体实际 yaw − row0.yaw

        ⚠️ 偏航对齐是踩出来的：`hold + goal_yaw` 的航向计划会让第一帧就命令
           yaw=+90°，而接管时机体实际朝向不是这个值 —— 等于弹一个 90° 偏航阶跃，
           姿态猛转 + 推力方向偏斜，实测直接把机器从 1.4 m 撑到地面。
           P3 用的是 yaw_rate（相对角速度，0 就不转），所以从没暴露过这个问题。

        ⚠️ 垂直方向对齐也是踩出来的（alt_mode）：SRP 的空中轨迹是**从地面
           0.095 m 爬到目标高度**（它假设自己要从地面起飞）。而 PX4 执行前
           已经用 AUTO.TAKEOFF 悬停在 1.76 m，若三个轴都做相对平移，终点就变成
           1.76 + (1.5 - 0.095) = 3.17 m —— 实测 act_d 末帧 −2.830，即真的飞到
           2.83 m，超出 SRP max_z=3.0。所以垂直方向默认取：
             "hold_end"（默认）恒定在轨迹终点高度（爬升段已由 AUTO.TAKEOFF 完成）
             "absolute"        用轨迹绝对高度（轨迹起点就是巡航高度时适用；
                               **SRP 直接规划到地面的带速触地轨迹必须用它**）
             "relative"        原行为（整体平移到接管点）

        switch_lead_s —— 非 None 时启用"带速触地收尾"（**旧的时间触发**）：
        轨迹末端 `switch_lead_s` 前发 `187 param7=2` 把模式舵机切到地面档。

        gear_travel_s —— **推荐用这个**（与 004 / 001 一致）：按【高度】触发切档
            gear_h = min(gear_alt_max_m, ground_alt + gear_travel_s × vd_实测)
        即"让舵机行程正好在断桨高度结束"。给了它时 `switch_lead_s` 被忽略。
        ⚠️ 为什么不用时间触发：轨迹末端高度不可靠（实测出现过
           "轨迹跑完仍未触地"），按剩余时间切会在**半空中**就把桨切掉 = 自由落体；
           按高度触发则天然鲁棒 —— 无论轨迹停在哪，门限都是相对地面算的。

        触地（alt < ground_alt + touchdown_below_m）后切 `AUTO.EXTERNAL1` 交给
        地面驱动模块。这样一条 MINCO 轨迹就能从悬停一路飞完到触地，
        不需要在轨迹层面拼接。

        fold_deg —— 非 None 时启用【边降边折】（与 004 `descend_fold_gear()` 一致）：
            下降到 alt ≤ fold_alt_m 时开始，`fold_ramp_s` 秒梯形曲线把摆臂
            （`187 param7=1`）折到 fold_deg。
        ⚠️ **非阻塞**：只在每帧插一条 187，轨迹设定值照常 50 Hz 下发。
           不能用 `fold_arm()` —— 那是阻塞的（内部自己发位置保持设定值
           并 pump hold_s 秒），会把轨迹时钟停住，恢复后位置指令跳变一大截。
        ⚠️ 必须在 34° 构型已经建立**之后**再判触地：34° 时轮子比桨位低 4.3 cm，
           `px4_ground_alt_m` 就是按这个构型标的。
        """
        mav = self.mav
        origin_stream = np.asarray(rows[0]["p_ned"], dtype=float)
        self.p0_ned = np.array([mav.n, mav.e, mav.d], dtype=float)
        self.yaw_offset = wrap_pi(float(mav.psi) - float(rows[0]["yaw_ned"]))
        print(f"  轨迹首帧 NED={np.round(origin_stream, 3)} → 接管点 "
              f"{np.round(self.p0_ned, 3)}")
        print(f"  偏航对齐：机体实际 {math.degrees(mav.psi):+.1f}°，"
              f"首帧计划 {math.degrees(rows[0]['yaw_ned']):+.1f}° → "
              f"偏置 {math.degrees(self.yaw_offset):+.1f}°")
        # ⚠️ rows 的 p_ned 是**相对轨迹起点**的（首帧恒为 0），不是绝对坐标。
        #    所以「绝对高度」必须用 alt_origin（轨迹起点的 ENU 高度）换算：
        #        ENU 高度 = base − p_ned[2]      （NED 的 z 向下为正）
        #        NED 指令 = −ENU 高度 = p_ned[2] − base
        #    早期直接把 p_ned[2] 当高度用，导致**下降轨迹**（p_ned[2] 为正）
        #    被算成「地下 1.4 m」——实测机器人接管后 1 s 内从 1.19 m 猛掉到
        #    0.23 m，触地法向速度 −0.323 m/s（要求 ≤0.08）。
        base = float(alt_origin) if alt_origin is not None else 0.0
        if alt_mode == "absolute":
            z_pick = lambda row: float(row["p_ned"][2]) - base     # noqa: E731
            print(f"  垂直对齐：absolute（基准高度 {base:.3f} m，"
                  f"末帧 {base - float(rows[-1]['p_ned'][2]):.3f} m）")
        elif alt_mode == "hold_end":
            z_fix = float(rows[-1]["p_ned"][2]) - base
            z_pick = lambda row: z_fix                              # noqa: E731
            print(f"  垂直对齐：hold_end（恒定 {(-z_fix):.2f} m，"
                  f"不随轨迹平移）")
        else:
            z_pick = None
            print("  垂直对齐：relative（整体平移到接管点，⚠️ 会抬高轨迹）")

        T_total = float(rows[-1]["t"])
        td_mode = (gear_travel_s is not None) or (switch_lead_s is not None)
        # 只有【没给 gear_travel_s】时才退回时间触发
        t_switch = ((T_total - switch_lead_s)
                    if (switch_lead_s is not None and gear_travel_s is None)
                    else None)
        if gear_travel_s is not None:
            print(f"  带速触地收尾：档位按【高度】触发 —— gear_h = "
                  f"min({gear_alt_max_m:.2f}, {ground_alt:.3f} + "
                  f"{gear_travel_s:.2f}×vd_实测)；触地判定 alt < "
                  f"{ground_alt + touchdown_below_m:.3f} m")
        elif t_switch is not None:
            print(f"  带速触地收尾：{t_switch:.2f} s 切地面档（触地前 "
                  f"{switch_lead_s} s）；触地判定 alt < "
                  f"{ground_alt + touchdown_below_m:.3f} m")
        switched = False
        touched = False
        v_touch = None
        # 档位高度门限用的状态：下降率取 0.4 s 窗口的位置差分（与 004 一致）
        alt_hist: list[tuple[float, float]] = []
        vd_filt = 0.10
        gear_h = float("nan")
        # 非阻塞折展状态（边降边折）
        fold_sent = False
        fold_done = (fold_deg is None)
        fold_t0 = 0.0
        fold_last_deg = 0.0
        gear_wait_warned = False
        if fold_deg is not None:
            print(f"  折展：按【高度】在空中展开 —— alt ≤ {fold_alt_m:.2f} m 开始，"
                  f"{fold_ramp_s:.2f} s 梯形 → {fold_deg:.0f}°（边降边折，不悬停）")

        period = 1.0 / rate_hz
        t_start = time.time()
        bad_since = None
        n = 0
        next_show = 0.0          # 进度打印节流：每秒一次（按帧数算在 50 Hz 下会刷屏）
        for row in rows:
            t_rel = float(row["t"])
            if max_duration_s is not None and t_rel > max_duration_s:
                print(f"  到达时长上限 {max_duration_s:.1f}s，停止")
                break
            # 节拍：等到该发这一帧的时刻
            while time.time() - t_start < t_rel:
                mav.poll()
                time.sleep(0.004)
            t_send = time.time() - t_start

            # ── 非阻塞折展：边下降边折（与 004 的 descend_fold_gear 一致）──
            # ⚠️ 用墙钟 `time.time()` 而不是轨迹时间：轨迹帧可能被 max_duration
            #    截断或节拍叠加，用墙钟才能保证梯形斜坡的物理时长是准的。
            if fold_deg is not None and not fold_done:
                alt_f = self.altitude()
                if (not fold_sent) and alt_f <= fold_alt_m:
                    fold_sent = True
                    fold_t0 = time.time()
                    print(f"    t={t_send:5.2f}s  ✔ 折展开始 alt={alt_f:.3f} ≤ "
                          f"{fold_alt_m:.2f} m → {fold_deg:.0f}°"
                          f"（{fold_ramp_s:.2f} s 梯形）", flush=True)
                if fold_sent:
                    fold_last_deg = fold_profile(time.time() - fold_t0, fold_deg,
                                                 fold_ramp_s, fold_acc_s, "trap")
                    mav.cmd(187, fold_last_deg / 26.0 - 1.0, 0, 0, 0, 0, 0, 1.0)
                    if fold_last_deg >= fold_deg - 1e-9:
                        fold_done = True
                        print(f"    t={t_send:5.2f}s  ✔ 折展完成 "
                              f"{fold_deg:.0f}°（alt={self.altitude():.2f} m）",
                              flush=True)

            if td_mode and not switched:
                # ⚠️ 触地前**只切模式舵机档位**，绝不能同时切 EXTERNAL1：
                #    实测一旦切走 Offboard 就失去位置控制，高度卡住不降
                alt_now = self.altitude()
                alt_hist.append((t_send, alt_now))
                while len(alt_hist) > 2 and t_send - alt_hist[0][0] > 0.40:
                    alt_hist.pop(0)
                if (len(alt_hist) >= 3
                        and (alt_hist[-1][0] - alt_hist[0][0]) > 0.15):
                    (t0h, a0h), (t1h, a1h) = alt_hist[0], alt_hist[-1]
                    vd_filt = clamp((a0h - a1h) / (t1h - t0h), 0.02, 0.60)

                if gear_travel_s is not None:
                    gear_h = min(gear_alt_max_m,
                                 ground_alt + gear_travel_s * vd_filt)
                    fire = alt_now <= gear_h
                    why = (f"alt={alt_now:.3f} ≤ gear_h={gear_h:.3f}"
                           f"，vd={vd_filt:.2f} m/s")
                else:
                    fire = t_send >= t_switch
                    why = f"时间 {t_send:.2f}s"

                if fire and not fold_sent:
                    # ⚠️ 真正的硬约束只是「**轮子接地时**摆臂已经是 34°」，
                    #    并不要求「折完才能发切档」。所以只在【折展还没开始】
                    #    时才推迟，两者一旦都启动就让它们**并发**跑：
                    #        折展 0.7 s  ┐
                    #        切档 1.0 s  ┴→ 都在触地前完成，桨也不会滞留
                    #    2026-12-05 实测（0.45 m，过严门控 = 等折完才切档）：
                    #    啮合硬是拖到触地后 0.77 s，桨白转 0.77 s。
                    if not gear_wait_warned:
                        gear_wait_warned = True
                        print(f"    ⏳ 到切档门限 gear_h={gear_h:.3f} 但折展尚未开始，"
                              f"推迟到折展启动后再切", flush=True)
                    fire = False

                if fire:
                    mav.cmd(187, 1.0, 0, 0, 0, 0, 0, 2)             # 模式舵机 → 地面
                    switched = True
                    print(f"    t={t_send:5.2f}s  ✔ 已切地面档 187→param7=2"
                          f"（{why}，仍保持 Offboard）", flush=True)

            cmd_p = self.p0_ned + (np.asarray(row["p_ned"], dtype=float) - origin_stream)
            if z_pick is not None:
                cmd_p[2] = z_pick(row)
            v = np.asarray(row["v_ned"], dtype=float)
            a = np.asarray(row["a_ned"], dtype=float)
            # ★ 末段下降速度硬限幅（安全函）
            # 2026-12-05 实测（fold_alt=0.65）：折展后车比轨迹高，PX4 在最后
            # 0.3 m 里俯冲追高度 —— 触地时**实测**法向速度 −0.434 m/s
            # （指令 −0.215），判据是 ≤0.08，超出 5 倍。
            # 这里直接给垂直速度封顶：不管轨迹要求多少，贴地前一律 ≤ land_vz_max。
            # ⚠️ NED 的 vz **正值 = 下降**，所以限的是 `v[2]` 的上限。
            if land_vz_max_mps > 0 and self.altitude() < land_guard_h_m:
                if float(v[2]) > land_vz_max_mps:
                    v = v.copy()
                    v[2] = land_vz_max_mps
            yaw_cmd = wrap_pi(float(row["yaw_ned"]) + self.yaw_offset)
            self.send_pos_vel_acc(cmd_p, v, a, yaw_cmd)
            mav.poll()
            act_p = np.array([mav.n, mav.e, mav.d], dtype=float)
            if not np.all(np.isfinite(act_p)):
                raise RuntimeError("收到非有限的 LOCAL_POSITION_NED")

            self.log.append({
                "t": t_send,
                "t_cmd": t_rel,
                "cmd": cmd_p.copy(),
                "act": act_p.copy(),
                "cmd_v": v.copy(),
                "act_v": np.array([mav.vn, mav.ve, 0.0], dtype=float),
                "cmd_yaw": yaw_cmd,
                "act_yaw": float(mav.psi),
                "executor": row.get("executor", ""),
            })
            n += 1
            if t_send >= next_show:
                next_show = t_send + 1.0
                eh = float(np.linalg.norm((act_p - cmd_p)[:2]))
                _tp = _truth_pose()
                _ts = (f"  真值高度 {_tp[2]:.2f} m"
                       f"（EKF−真值 {self.altitude() - _tp[2]:+.2f}）"
                       if _tp else "  真值：无流")
                print(f"    t={t_send:5.2f}s  水平误差 {eh:.3f} m  "
                      f"高度(EKF) {self.altitude():.2f} m{_ts}", flush=True)

            # 触地检测（只在启用带速触地收尾时）
            if td_mode and not touched:
                alt_now = self.altitude()
                if alt_now <= ground_alt + touchdown_below_m:
                    touched = True
                    # 用指令速度而非实测速度：触地瞬间实测会被接触力污染
                    # ★ 2026-12-05：同时也把**实测**垂直速度算出来（最近 ~5 帧
                    #   act[2] 差分），否则分不清“指令就大”还是“跟着指令跑偏”。
                    vz_act = float("nan")
                    if len(self.log) >= 5:
                        prev = self.log[-5]
                        dtl = t_send - float(prev["t"])
                        if dtl > 1e-3:
                            vz_act = (float(act_p[2]) - float(prev["act"][2])) / dtl
                    v_touch = {"h": float(np.linalg.norm(v[:2])),
                               "vz": -float(v[2]), "alt": alt_now, "t": t_send,
                               "vz_act": -vz_act, "ekf_d": float(mav.d)}
                    print(f"    t={t_send:5.2f}s  ✔ 触地（alt={alt_now:.3f}）"
                          f"  水平={v_touch['h']:.3f} m/s  "
                          f"法向指令={v_touch['vz']:+.3f} "
                          f"实测={v_touch['vz_act']:+.3f} m/s", flush=True)
                    mav.cmd(CMD_SET_MODE, 1.0, float(M_MAIN_AUTO),
                            float(M_SUB_EXTERNAL1))
                    print("      已切 AUTO.EXTERNAL1（地面驱动接管）", flush=True)
                    break

            # 安全：持续超差则中止。⚠️ 接近地面时不判 —— 带速触地的末段
            # 位置误差本来就会被地面接触放大，那时中止只会打断正常落地。
            eh = float(np.linalg.norm((act_p - cmd_p)[:2]))
            if eh > err_abort_m and (not td_mode or self.altitude() > 0.30):
                bad_since = bad_since or time.time()
                if time.time() - bad_since > abort_persist_s:
                    self.aborted = f"水平误差 {eh:.3f} m 超过 {err_abort_m} m 持续 " \
                                   f"{abort_persist_s:.1f}s"
                    print(f"  ⚠️ 中止：{self.aborted}")
                    break
            else:
                bad_since = None

        # 轨迹跑完仍未触地（PX4 跟踪有滞后）：保持末端 setpoint 继续等。
        # ⚠️ 必须**保留末端速度**而不是归零 —— 实测若这里收成 0，
        #    落到地面那一刻水平速度就是 0.000 m/s（带速触地验收直接失败）。
        if td_mode and not touched and rows:
            print(f"  ⚠️ 轨迹跑完仍未触地，保持末端 setpoint 再等 {hold_s:.0f} s")
            if not switched:
                # 保底：高度门限一直没触发（轨迹停得太高）也不能让桨继续转
                mav.cmd(187, 1.0, 0, 0, 0, 0, 0, 2)
                switched = True
                print(f"    ⚠️ 高度门限未触发（gear_h={gear_h:.3f}），"
                      f"保底切地面档 187→param7=2（alt={self.altitude():.3f}）",
                      flush=True)
            if fold_deg is not None and not fold_done:
                # 保底：轨迹在折展门限之上就结束了 → 直接把摆臂锁到目标角
                mav.cmd(187, fold_deg / 26.0 - 1.0, 0, 0, 0, 0, 0, 1.0)
                fold_done = True
                fold_last_deg = fold_deg
                print(f"    ⚠️ 轨迹跑完时折展未触发（alt={self.altitude():.3f}），"
                      f"保底折到 {fold_deg:.0f}°", flush=True)
            last = rows[-1]
            last_p = np.asarray(last["p_ned"], dtype=float).copy()
            last_v = np.asarray(last["v_ned"], dtype=float)
            last_yaw = wrap_pi(float(last["yaw_ned"]) + self.yaw_offset)
            last_p[2] -= 0.4          # 目标再往下压，位置环一直有下降指令
            hold0 = time.time()
            while time.time() - hold0 < hold_s:
                self.send_pos_vel_acc(last_p, last_v, np.zeros(3), last_yaw)
                mav.poll()
                alt_now = self.altitude()
                if alt_now <= ground_alt + touchdown_below_m:
                    touched = True
                    v_touch = {"h": float(np.linalg.norm(last_v[:2])),
                               "vz": -float(last_v[2]), "alt": alt_now,
                               "t": time.time() - t_start}
                    print(f"    ✔ 保持段中触地（alt={alt_now:.3f}）"
                          f"  水平={v_touch['h']:.3f} m/s  "
                          f"法向={v_touch['vz']:+.3f} m/s", flush=True)
                    mav.cmd(CMD_SET_MODE, 1.0, float(M_MAIN_AUTO),
                            float(M_SUB_EXTERNAL1))
                    print("      已切 AUTO.EXTERNAL1（地面驱动接管）", flush=True)
                    break
                time.sleep(0.02)

        self.touchdown_result = {"switched": switched, "touched": touched,
                                 "touchdown": v_touch,
                                 "fold_deg": fold_last_deg,
                                 "fold_done": fold_done}
        return self.log

    # ---------------------------------------------------------- 带速触地
    def track_touchdown(self, rows, *, rate_hz: float, switch_lead_s: float = 0.25,
                        ground_alt: float = 0.03, touchdown_below_m: float = 0.04):
        """执行「带速触地」末段。

        与 track() 的三点不同：
          ① 触地前 switch_lead_s 发 `187 param7=2`（模式舵机 → 135° 地面）
             并切 AUTO.EXTERNAL1，让地面驱动模块接管
          ② 检测到触地就停（不等全程跑完）
          ③ 不中止：本段末尾速度很小，水平误差阈值不适用

        参数
        ----
        rows : 落地段指令行（p_ned / v_ned / a_ned / yaw_ned / t），
               由 touchdown.sample() 生成后做 ENU→NED 变换得到
        switch_lead_s : 触地前多久切档（001-touchdown 实测的 0.25 s）
        ground_alt : 站立时的高度（实测约 0.10 m）
        """
        mav = self.mav
        origin = np.asarray(rows[0]["p_ned"], dtype=float)
        self.p0_ned = np.array([mav.n, mav.e, mav.d], dtype=float)
        self.yaw_offset = wrap_pi(float(mav.psi) - float(rows[0]["yaw_ned"]))
        T = float(rows[-1]["t"])
        t_switch = max(0.0, T - switch_lead_s)
        print(f"  落地段 {T:.2f} s，将在 {t_switch:.2f} s 切档"
              f"（触地前 {switch_lead_s} s）；触地判定 alt < "
              f"{ground_alt + touchdown_below_m:.3f} m")

        t_start = time.time()
        switched = False
        touched = False
        v_at_touch = None
        for row in rows:
            t_rel = float(row["t"])
            while time.time() - t_start < t_rel:
                mav.poll()
                time.sleep(0.004)
            t_send = time.time() - t_start

            if not switched and t_send >= t_switch:
                # ⚠️ 触地前**只切模式舵机档位**，绝不能同时切 EXTERNAL1：
                #    实测一旦切走 Offboard 就失去位置控制，高度卡在 0.47 m 不动
                mav.cmd(187, 1.0, 0, 0, 0, 0, 0, 2)                     # 模式舵机 → 地面
                switched = True
                print(f"    t={t_send:5.2f}s  ✔ 已切地面档 187→param7=2"
                      f"（alt={self.altitude():.2f}，仍保持 Offboard）", flush=True)

            cmd_p = self.p0_ned + (np.asarray(row["p_ned"], dtype=float) - origin)
            # ⚠️ 垂直方向必须用**绝对**高度：地面固定在地面 0.095 m。
            #    若沿用相对偏移，接管点偏高 0.35 m 落点就偏高 0.35 m
            #    （实测 --skip-air 时最低只到 0.443 m，触地判定永远达不到）
            cmd_p[2] = float(row["p_ned"][2])
            v = np.asarray(row["v_ned"], dtype=float)
            a = np.asarray(row["a_ned"], dtype=float)
            yaw_cmd = wrap_pi(float(row["yaw_ned"]) + self.yaw_offset)
            self.send_pos_vel_acc(cmd_p, v, a, yaw_cmd)
            mav.poll()

            act_p = np.array([mav.n, mav.e, mav.d], dtype=float)
            alt = self.altitude()
            self.log.append({
                "t": t_send, "t_cmd": t_rel,
                "cmd": cmd_p.copy(), "act": act_p.copy(),
                "cmd_v": v.copy(),
                "act_v": np.array([mav.vn, mav.ve, 0.0], dtype=float),
                "alt": alt,
                "cmd_yaw": yaw_cmd, "act_yaw": float(mav.psi),
                "executor": row.get("executor", "touchdown"),
            })

            if not touched and alt <= ground_alt + touchdown_below_m:
                touched = True
                # 触地瞬间的速度：用指令速度（实际速度会被地面接触污染）
                # ⚠️ row["v_ned"] 是 NED，下降时 vd 为**正**；这里取负号转回
                #    ENU 语义（下降为负），与 config 的 max_normal_speed 同号
                v_at_touch = {"h": float(np.linalg.norm(v[:2])), "vz": -float(v[2]),
                              "alt": alt, "t": t_send}
                print(f"    t={t_send:5.2f}s  ✔ 触地（alt={alt:.3f}）"
                      f"  水平={v_at_touch['h']:.3f} m/s  "
                      f"法向={v_at_touch['vz']:+.3f} m/s", flush=True)
                # 触地后才交给地面驱动模块
                mav.cmd(CMD_SET_MODE, 1.0, float(M_MAIN_AUTO),
                        float(M_SUB_EXTERNAL1))
                print("      已切 AUTO.EXTERNAL1（地面驱动接管）", flush=True)
                break

        if not touched and rows:
            print("  ⚠️ 轨迹跑完仍未触地，保持末端 setpoint 再等 10 s")
            last = rows[-1]
            last_p = self.p0_ned + (np.asarray(last["p_ned"], dtype=float) - origin)
            last_p[2] = float(last["p_ned"][2])
            last_yaw = wrap_pi(float(last["yaw_ned"]) + self.yaw_offset)
            # ⚠️ 保持段必须**保留末端速度**而不是归零：PX4 跟踪有滞后，实测
            #    轨迹 6.4 s 跑完时还差 0.09 m，若这里把速度收成 0，落到地面
            #    那一刻水平速度已经是 0.000 m/s（验收直接失败）。
            last_v = np.asarray(last["v_ned"], dtype=float)
            # 目标再往下压 0.4 m，让位置环一直有下降指令（不会停在半空）
            last_p = last_p.copy()
            last_p[2] -= 0.4
            hold0 = time.time()
            while time.time() - hold0 < 10.0:
                self.send_pos_vel_acc(last_p, last_v, np.zeros(3), last_yaw)
                mav.poll()
                alt = self.altitude()
                if alt <= ground_alt + touchdown_below_m:
                    touched = True
                    v_at_touch = {"h": float(np.linalg.norm(last_v[:2])),
                                  "vz": -float(last_v[2]), "alt": alt,
                                  "t": time.time() - t_start}
                    print(f"    ✔ 保持段中触地（alt={alt:.3f}）"
                          f"  水平={v_at_touch['h']:.3f} m/s  "
                          f"法向={v_at_touch['vz']:+.3f} m/s", flush=True)
                    mav.cmd(CMD_SET_MODE, 1.0, float(M_MAIN_AUTO),
                            float(M_SUB_EXTERNAL1))
                    print("      已切 AUTO.EXTERNAL1（地面驱动接管）", flush=True)
                    break
                time.sleep(0.02)

        return self.log, {"switched": switched, "touched": touched,
                          "touchdown": v_at_touch}

    # ---------------------------------------------------------- 收尾
    def land(self):
        """切 POSCTL 再 AUTO.LAND，最后上锁。失败不抛异常（收尾优先）。"""
        mav = self.mav
        try:
            ensure_mode(mav, M_MAIN_POSCTL, 0, "POSCTL", tries=3)
            mav.pump(0.5)
            # ⚠️ cmd(c, p1, p2, p3)：p1 是 mode flag，p2 是 main，p3 是 sub。
            #    早先写成 cmd(CMD_SET_MODE, MAIN_AUTO, 6) 会把取值错位到 p1/p2。
            mav.cmd(CMD_SET_MODE, 1.0, float(M_MAIN_AUTO), 6.0)   # AUTO.LAND
            t0 = time.time()
            while time.time() - t0 < 40:
                mav.poll()
                if self.altitude() < 0.10 and not mav.armed:
                    break
                time.sleep(0.05)
            mav.cmd(CMD_ARM, 0.0)                      # 上锁
            mav.pump(0.5)
            print(f"  已降落并上锁（alt={self.altitude():.2f}, armed={mav.armed}）")
        except Exception as e:                          # noqa: BLE001
            print(f"  收尾时出现问题（已忽略）：{e}")


# ------------------------------------------------------------------ 指标
def tracking_metrics(log: list[dict]) -> dict:
    """从"指令 vs 实际"日志算跟踪质量"""
    if not log:
        return {"ok": False, "reason": "没有记录"}
    C = np.array([r["cmd"] for r in log])
    A = np.array([r["act"] for r in log])
    T = np.array([r["t"] for r in log])
    e = A - C
    eh = np.linalg.norm(e[:, :2], axis=1)
    ev = np.abs(e[:, 2])

    # 纯滞后估计：把实际位置沿时间平移，找误差最小的偏移
    best = (0.0, 1e9)
    for lag_n in range(-30, 31):
        idx = np.arange(len(A))
        j = np.clip(idx - lag_n, 0, len(A) - 1)
        m = float(np.mean(np.linalg.norm((A[j] - C)[:, :2], axis=1)))
        if m < best[1]:
            best = (lag_n * float(T[1] - T[0]) if len(T) > 1 else 0.0, m)

    return {
        "ok": True,
        "n_samples": len(log),
        "duration_s": round(float(T[-1] - T[0]), 3),
        "err_h_rms_m": round(float(np.sqrt(np.mean(eh ** 2))), 4),
        "err_h_max_m": round(float(eh.max()), 4),
        "err_v_rms_m": round(float(np.sqrt(np.mean(ev ** 2))), 4),
        "err_v_max_m": round(float(ev.max()), 4),
        "err_3d_rms_m": round(float(np.sqrt(np.mean(np.sum(e ** 2, axis=1)))), 4),
        "final_err_h_m": round(float(eh[-1]), 4),
        "best_lag_s": round(best[0], 3),
        "err_h_at_best_lag_m": round(best[1], 4),
    }


def _selftest() -> int:
    """不需要 PX4：验证接管点对齐与指标计算"""
    print("=== px4_track 自测 ===")
    # 对齐：轨迹首帧 (10,20,-1) 映射到接管点 (0,0,-1.5)
    rows = [{"t": 0.0, "p_ned": np.array([10.0, 20.0, -1.0]),
             "v_ned": np.zeros(3), "a_ned": np.zeros(3), "yaw_ned": 0.0},
            {"t": 0.1, "p_ned": np.array([10.5, 20.0, -1.5]),
             "v_ned": np.zeros(3), "a_ned": np.zeros(3), "yaw_ned": 0.0}]
    p0 = np.array([0.0, 0.0, -1.5])
    origin = rows[0]["p_ned"]
    cmd0 = p0 + (rows[0]["p_ned"] - origin)
    cmd1 = p0 + (rows[1]["p_ned"] - origin)
    assert np.allclose(cmd0, p0), cmd0
    assert np.allclose(cmd1, [0.5, 0.0, -2.0]), cmd1
    print(f"  对齐：首帧→接管点 {np.round(cmd0,2)}，次帧 {np.round(cmd1,2)}  ✅")

    # 指标：完美跟踪应为 0
    log = [{"t": 0.0, "cmd": np.array([0., 0., -1.]), "act": np.array([0., 0., -1.]),
            "cmd_v": np.zeros(3), "act_v": np.zeros(3)},
           {"t": 0.1, "cmd": np.array([1., 0., -1.]), "act": np.array([1., 0., -1.]),
            "cmd_v": np.zeros(3), "act_v": np.zeros(3)}]
    m = tracking_metrics(log)
    assert m["err_h_max_m"] == 0.0 and m["err_v_max_m"] == 0.0, m
    print(f"  完美跟踪误差 {m['err_h_max_m']} m  ✅")

    log[1]["act"] = np.array([1.0, 0.2, -1.1])
    m = tracking_metrics(log)
    print(f"  注入 (0,0.2,-0.1) 偏差 → 水平 max {m['err_h_max_m']} m，"
          f"垂直 max {m['err_v_max_m']} m  ✅")
    assert abs(m["err_h_max_m"] - 0.2) < 1e-9 and abs(m["err_v_max_m"] - 0.1) < 1e-9
    print("自测通过")
    return 0


if __name__ == "__main__":
    sys.exit(_selftest())
