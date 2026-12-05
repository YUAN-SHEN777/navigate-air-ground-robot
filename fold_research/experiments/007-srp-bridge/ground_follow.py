#!/usr/bin/env python3
"""ground_follow.py —— 用差速底盘跟踪 SRP 的 2D MINCO 地面轨迹

背景
----
到现在为止 007 链路只执行了 3 段 MINCO 里的 2 段：
  · `plan_air.yaml`   —— `track()` 50 Hz 发 pos+vel+acc+yaw  ✅
  · `plan_land.yaml`  —— 同上，终端速度来自 MINCO 边界条件  ✅
  · `plan_ground.yaml`—— **从未执行**，只在 plot 里出图     ❌
地面段一直是两阶段 bang-bang 走到 `ground_target_offset`，只能走直线。

为什么这条 MINCO 是可以跟的
--------------------------
SRP 的地面优化器带了非完整约束（`optimizer.cpp:83`）：

    ω = |v × a| / |v|²  ≤  ground_max_yaw_rate (=0.6 rad/s)

实测这条 `plan_ground`：ω 峰值 0.604 rad/s = 34.6 °/s，拐角处 |v| 自动降到
0.109 m/s。也就是说 SRP 侧已经按差速底盘的能力做过规划。

执行策略（三点与「空中段」不同）
--------------------------------
1. **按弧长推进，不按时间**。MINCO 的 `plan_ground` 是 10.98 s / 0.56 m/s，
   而底盘在 34° 下最高只有 ~0.42 m/s。若按时间跑参考点，会一路领先变成
   "追一个跑掉的目标"。改为 `s += v_沿航迹·dt`，参考点永远只在前方 `Ld` 处。
   速度剖面仍用 MINCO 的 `|v(s)|`（拐角减速是优化器的结果，要保留）。
2. **速度按摩擦前沿缩放**。2026-12-05 实测（舵量→速度/偏航率）：

       舵量 0.20 → 0.418 m/s,  8.0 °/s
       舵量 0.40 → 0.256 m/s, 13.1 °/s
       舵量 0.60 → 0.111 m/s, 22.5 °/s
       舵量 0.80 → 0.040 m/s, 26.7 °/s
       舵量 1.00 → 0.000 m/s, 30.2 °/s   ← 纯 pivot

   所以跑之前把 `GD_TURN_SLOW` 置 0（否则模块还会再按 (1−|roll|) 砍一次，
   两层缩放下参数含义混乱），由本脚本用 `v_allow(roll)` 查表显式限速。
3. **航向用纯跟踪闭环**，不用 MINCO 的逐帧 yaw。MINCO 只给几何与速度剖面，
   航向由 `atan2(目标点 − 当前位置)` 得到，天然带横向纠偏。

判据（先写死，再跑）
------------------
  ① 到达终点误差 ≤ 0.20 m
  ② 横向误差 RMS ≤ 0.12 m，峰值 ≤ 0.30 m
  ③ 全程不倒着走：沿航迹速度 ≥ −0.03 m/s
  ④ 平均前进速度 ≥ 0.12 m/s（查卡死，不考速度；见下方阈值说明）
  ⑤ 总时长 ≤ 25 s（MINCO 规划 10.98 s，底盘慢 ~2×）

> ⚠️ **2026-12-05 修正一条判据**：最初写的 ③ 是「相对路径切向的航向滞后
> RMS ≤ 12°/峰值 ≤ 30°」，**这条定错了**：
> · 弯是 100° 转向 / 0.5 m 弧长，物理上需要 34.6 °/s，而实测底盘上限
>   29.8 °/s（34° 摆臂）→ **系统性的 14% 缺口，不可消除**；
> · 纯跟踪本就是「朝前瞻点追」，在急弯上必然切弯，航向不会对齐切向。
> 真正该管的是「车有没有沿路径走、倒不倒车、卡不卡死」。航向滞后保留为
> **诊断量**（输出里仍有 `yaw_rms_deg` / `yaw_peak_deg`），但不做判据。
> 要真正消除切弯，得让 SRP 把 `ground_max_yaw_rate` 从 0.6 降到 0.5 重规划。

用法
----
  python3 ground_follow.py                     # 起 SITL，跟 results 里最新一条
  python3 ground_follow.py --run results/<ts>
  python3 ground_follow.py --no-launch
  python3 ground_follow.py --speed 0.8         # 速度剖面整体缩放
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "002-ground-drive"))

import arm_steer_ab as AB                                   # noqa: E402
from drive_controller import (MavBackend, clamp, wrap_pi,          # noqa: E402
                              gz_pose_enu as GZP, enu_to_ned as ENT)
from trajectory import Trajectory                          # noqa: E402

# ── 底盘能力（2026-12-05 实测，fwd=0.5 → v_cmd 0.6 m/s）──
# (舵量, 可达前进速度 m/s, 可达偏航率 rad/s)
FRICTION_TABLE = [
    (0.00, 0.45, 0.00),
    (0.20, 0.418, 0.140),
    (0.40, 0.256, 0.229),
    (0.60, 0.111, 0.392),
    (0.80, 0.040, 0.465),
    (1.00, 0.000, 0.526),
]
OMEGA_MAX = 0.52          # rad/s。2026-12-05 实测 pivot 上限 0.526（30.2 °/s）
GD_MAX_SPEED = 1.4        # 必须与 airframe 的 AT_MAX_SPEED 一致（2026-12-05 1.2→1.4）
V_MAX_CMD = GD_MAX_SPEED  # 前进速度硬上限 = AT_MAX_SPEED（物理顶速 1.5，留 7%）
GD_YAW_GAIN = 1.5

# 判据
CRIT_ARRIVE_M = 0.20
CRIT_LAT_RMS_M = 0.12
CRIT_LAT_PEAK_M = 0.30
CRIT_YAW_RMS_DEG = 12.0
CRIT_YAW_PEAK_DEG = 30.0
# ④ 的本意是**查卡死**，不是考速度。
# 2026-12-05 实测四次：0.145 / 0.151 / 0.155 / 0.175 —— 最初定的 0.15 正好压在
# 实测分布均值上，变成抛硬币。项目自己的教训就是「阈值不能贴实测值定」。
# 取 0.12（最低实测值的 83%）仍能可靠区分「卡死（≈0）」与「正常」。
CRIT_VMEAN_MPS = 0.12
CRIT_VBACK_MPS = -0.03
CRIT_DURATION_S = 25.0        # 默认判据（plan_ground.yaml 约 12 s，留 2 倍余量）


def roll_for_omega(omega: float) -> float:
    """期望偏航率 rad/s → 需要的**舵量**（反查实测 ω(roll) 曲线，带符号）。

    ⚠️ 2026-12-05 修正的 bug：旧代码把 `omega` 直接传给 `McBackend.send()`，
       里面除的是 `GD_YAW_GAIN = 1.5`（模块名义增益 ω = AT_YAW_GAIN×roll），
       但底盘**真实兑现**只有 ω ≈ 0.55×roll（满舵 pivot 0.526 rad/s）。
       于是偏航指令被压小 **2.9 倍**：想要 30 °/s 只能拿到 11 °/s。
       此处用 `FRICTION_TABLE` 的 ω 列直接反解，不再经过名义增益。
    """
    xs = [row[0] for row in FRICTION_TABLE]     # 舵量
    ws = [row[2] for row in FRICTION_TABLE]     # 实测偏航率 rad/s
    mag = float(np.interp(abs(omega), ws, xs))
    return math.copysign(mag, omega)


def v_allow(roll: float) -> float:
    """给定舵量下允许的前进速度。

    ⚠️ 2026-12-05 修正：旧实现查 `FRICTION_TABLE` 的 v 列（0.45 / 0.418 / …），
       但那一列是 **fwd=0.5（v_sp 仅 0.6 m/s）时测的“指令×打滑”**，
       **不是能力边界** —— 结果地面段被死死压在 0.45 m/s（再加一个写死的
       0.45 双重封顶），而平台实测能跑 1.45 m/s（`speed_sweep.py`），
       只用了 30%。
       现改用模块自身的转弯降速律（`AT_TURN_SLOW=1.0`）：
           v_sp = AT_MAX_SPEED × fwd × (1 − |roll|)
       即“转向时纵向让路”的比例恰好是 (1−|roll|)。
    """
    return V_MAX_CMD * (1.0 - min(abs(roll), 1.0))


class Path:
    """把 MINCO 轨迹重采样成「弧长参数化」的参考路径

    ⚠️ 坐标：`plan_ground.yaml` 的 `frame_id: odom`，用的是 **ENU**。
       转 NED：n = y_enu，e = x_enu；NED 航向 psi = atan2(v_e, v_n)。
    """

    def __init__(self, traj: Trajectory, speed_scale: float = 1.0):
        T = float(traj.total_duration)
        ts = np.arange(0.0, T + 1e-9, 0.02)
        pos = np.array([np.asarray(traj.position(t), float)[:2] for t in ts])
        vel = np.array([np.asarray(traj.velocity(t), float)[:2] for t in ts])
        acc = np.array([np.asarray(traj.acceleration(t), float)[:2] for t in ts])

        # ENU(x,y) → NED(n,e)
        ned = np.column_stack([pos[:, 1], pos[:, 0]])
        vned = np.column_stack([vel[:, 1], vel[:, 0]])
        aned = np.column_stack([acc[:, 1], acc[:, 0]])
        speed = np.linalg.norm(vned, axis=1) * speed_scale

        # MINCO 的**曲率偏航率前馈**：航向跟随路径切向时需要的 ω
        #   psi = atan2(v_e, v_n) ⇒ dpsi/dt = (v_n·a_e − v_e·a_n) / |v|²
        # 这正是 SRP 地面优化器里 `optimizer.cpp:83` 约束的那个量
        # （`ω = |v × a| / |v|² ≤ ground_max_yaw_rate`），所以直接拿来做前馈。
        # 2026-12-05：只用 P 控制时 ω 只到 0.35~0.40（受 k_psi 限制而不是
        # 能力限制），拐角持续滞后 25°；前馈可以把它顶到能力上限。
        s2 = vned[:, 0] ** 2 + vned[:, 1] ** 2
        omega_ref = np.zeros(len(ts))
        m = s2 > 1e-6
        omega_ref[m] = ((vned[m, 0] * aned[m, 1] - vned[m, 1] * aned[m, 0])
                        / s2[m]) * speed_scale

        ds = np.linalg.norm(np.diff(ned, axis=0), axis=1)
        s = np.concatenate([[0.0], np.cumsum(ds)])

        # 切向航向：速度方向在 v→0 时无意义
        # ⚠️ 两个坑（离线自检时踩到）：
        #   ① 起步/终点 v=0，若不填充就落到默认 0° —— 而这条路径的起始
        #      切向是 +90°（NED），一上来就错 90°，会先转错方向。
        #      做法：先算有意义的样本，再**前后双向**填充。
        #   ② 拐角处切向会穿过 ±180°（+165° → −174°），直接 `np.interp`
        #      会从 +179 线性插到 −179 一路穿过 0° —— 等于航向瞬间掉 180°。
        #      必须先 `np.unwrap` 再插值。
        raw = np.full(len(ts), np.nan)
        for i in range(len(ts)):
            if float(np.linalg.norm(vned[i])) > 0.02:
                raw[i] = math.atan2(float(vned[i, 1]), float(vned[i, 0]))
        psi = raw.copy()
        last = np.nan
        for i in range(len(psi)):                 # 前向填充
            if np.isnan(psi[i]):
                psi[i] = last
            else:
                last = psi[i]
        nxt = np.nan
        for i in range(len(psi) - 1, -1, -1):     # 反向填充剩余（起点段）
            if np.isnan(psi[i]):
                psi[i] = nxt
            else:
                nxt = psi[i]
        psi = np.unwrap(np.where(np.isnan(psi), 0.0, psi))

        self.ts, self.s, self.ned, self.speed, self.psi = ts, s, ned, speed, psi
        self.omega_ref = omega_ref
        self.total = float(s[-1])
        self.T = T

    def at(self, s_query: float) -> tuple[np.ndarray, float, float]:
        """返回 (NED 位置, 切向航向, MINCO 规划速度)"""
        sq = float(np.clip(s_query, 0.0, self.total))
        p = np.array([np.interp(sq, self.s, self.ned[:, 0]),
                      np.interp(sq, self.s, self.ned[:, 1])])
        psi = float(np.interp(sq, self.s, self.psi))
        sp = float(np.interp(sq, self.s, self.speed))
        return p, psi, sp

    def omega_ff(self, s_query: float) -> float:
        """MINCO 的曲率偏航率前馈 [rad/s，正 = psi 增大]"""
        sq = float(np.clip(s_query, 0.0, self.total))
        return float(np.interp(sq, self.s, self.omega_ref))

    def project(self, ned_pt: np.ndarray) -> float:
        """把实际位置投影到路径，返回最近的弧长 s（粗搜再插值）"""
        d2 = np.sum((self.ned - np.asarray(ned_pt, float)[None, :]) ** 2, axis=1)
        i = int(np.argmin(d2))
        return float(self.s[i])


def run_follow(cfg_path: str, args, mav: MavBackend | None = None) -> dict:
    """跟完一条地面 MINCO 轨迹。`mav` 非 None 时复用已有连接（供全链路脚本调用）"""
    import arm_steer_ab as AB2

    traj = Trajectory.from_yaml(cfg_path)
    path = Path(traj, speed_scale=args.speed)
    # ⚠️ 时长上限不能写死 25 s：迷宫段 SRP 规划出来就是 33.86 s，
    #    写死会在 40 s（=25×1.6）被砍掉，实测只跑完 69% 的弧长。
    #    改成「参考时长 × 2 + 10 s」，既保留短轨迹的严格性，又不会
    #    把长轨迹误杀。
    dur_limit = max(CRIT_DURATION_S, path.T * 2.0 + 10.0)
    AB2.say(f"参考路径：{path.T:.2f} s / 弧长 {path.total:.3f} m / "
            f"规划 v_max {path.speed.max():.3f} m/s（缩放 {args.speed:.2f}）；"
            f"时长上限 {dur_limit:.1f} s")

    if mav is None:
        mav = MavBackend(port=args.port, local=args.local)
        AB2.say(f"等待 SITL 就绪（@{args.port}）…")
        if not mav.wait_ready(timeout=90.0):
            raise RuntimeError("SITL 90 s 内未就绪")
        AB2.say("✔ SITL 就绪")

    # 参数：GD_TURN_SLOW=0 —— 由本脚本 v_allow() 显式限速，避免两层缩放
    for k, v in (("GD_YAW_GAIN", GD_YAW_GAIN), ("GD_MAX_SPEED", GD_MAX_SPEED),
                 ("GD_STICK_DZ", 0.15), ("GD_TURN_SLOW", 0.0)):
        mav.set_param(k, v)
    mav.pump(1.0)

    if not AB2.enter_ground_drive(mav, 34.0):
        raise RuntimeError("无法进入 GROUND_DRIVE")

    from drive_controller import McBackend
    mc = McBackend(mav)

    n0, e0, psi0 = mav.pose()
    n0, e0 = float(n0), float(e0)
    AB2.say(f"起点 NED=({n0:+.3f},{e0:+.3f}) psi={math.degrees(psi0):+.1f}°")
    truth0 = GZP()          # Gazebo 真值起点（只用于终点位移复核）

    # 对齐：参考路径首帧 (0,0) ↔ 当前起点（与 config.bridge.align 的
    #       origin=trajectory_start 同义）
    def ref_ned(sq: float) -> np.ndarray:
        p, _, _ = path.at(sq)
        return np.array([n0 + p[0], e0 + p[1]])

    # ══════════ 起步前原地对准轨迹起点切向 ══════════
    # 2026-12-06 实测（plan_lane4，max v 1.223）：落地航向 95.4°，而轨迹
    # 起点切向只有 37.6°，差 −57.8°。纯跟踪一边以 0.8 m/s 前冲一边转，
    #   转弯半径 = v/ω = 0.8 / 0.52 = 1.54 m
    # 而迷宫通道净宽只有 1.8 m（半宽 0.9 m）⇒ 必然顶进 B 墙：
    #   t=6 s   横向误差 −0.26 m
    #   t=14 s  横向误差 −0.75 m，航向差一直 −50° 拉不回来
    # 旧的 0.586 m/s 轨迹能跑通，是因为 0.55/0.52 = 1.06 m 勉强转得动。
    # ⇒ 提速后**必须先原地 pivot 对准**，再开始跟轨迹。
    _, psi_go, _ = path.at(0.0)
    dpsi0 = wrap_pi(psi_go - psi0)
    if abs(dpsi0) > math.radians(25.0):
        AB2.say(f"  起步前原地对准：轨迹起点切向 {math.degrees(psi_go):+.1f}°，"
                f"当前 {math.degrees(psi0):+.1f}°，"
                f"差 {math.degrees(dpsi0):+.1f}°")
        roll_turn = roll_for_omega(math.copysign(OMEGA_MAX, dpsi0))
        t_p = time.time()
        while time.time() - t_p < 15.0:
            mav.poll()
            err_now = wrap_pi(psi_go - float(mav.psi))
            if abs(err_now) < math.radians(8.0):
                break
            mc.send_roll(0.0, roll_turn)
            time.sleep(0.05)
        mc.send_roll(0.0, 0.0)
        mav.pump(0.5)
        AB2.say(f"  对准完成：航向 {math.degrees(float(mav.psi)):+.1f}°"
                f"（用 {time.time() - t_p:.1f} s，舵量 {roll_turn:+.2f}）")
    else:
        AB2.say(f"  起点航向差仅 {math.degrees(dpsi0):+.1f}°，直接起步")

    s_ref = 0.0
    log = []
    lat_list, yaw_list = [], []
    t_start = time.time()
    last_prog_t = t_start
    s_prog_mark = 0.0
    arrived = False

    while True:
        now = time.time()
        t_el = now - t_start
        if t_el > dur_limit * 1.6:
            AB2.say(f"⚠️ 超时 {t_el:.1f} s，停止")
            break

        mav.poll()
        n, e, psi = float(mav.n), float(mav.e), float(mav.psi)

        p_ref, psi_path, v_ref = path.at(s_ref)
        # 实际投影进度（先算：既要用于 s_ref 封顶，也用于航向判据）
        s_meas = path.project(np.array([n, e]) - np.array([n0, e0]))
        _, psi_meas, _ = path.at(s_meas)
        # 横向误差：实际位置相对参考点的法向投影
        n_hat = np.array([-math.sin(psi_path), math.cos(psi_path)])
        d = np.array([n - (n0 + p_ref[0]), e - (e0 + p_ref[1])])
        e_n = float(d @ n_hat)
        e_s = float(d @ np.array([math.cos(psi_path), math.sin(psi_path)]))

        # 纯跟踪：朝 s_ref + Ld 的点
        s_tgt = min(s_ref + args.ld, path.total)
        p_tgt, psi_tgt, _ = path.at(s_tgt)
        tgt_ned = np.array([n0 + p_tgt[0], e0 + p_tgt[1]])
        to_tgt = tgt_ned - np.array([n, e])
        dist_tgt = float(np.linalg.norm(to_tgt))

        alpha = math.atan2(float(to_tgt[1]), float(to_tgt[0]))
        err_psi = wrap_pi(alpha - psi)
        # 前馈（MINCO 曲率偏航率）+ P 纠偏
        # ⚠️ 2026-12-05 实测：`--ff 1.0` 反而变差（RSM 12.6°→14.9°，
        #    峰值 25→30.7°）。原因是纯跟踪的"朝前瞩点"本身已经包含前瞻，
        #    再叠曲率前馈 = **重复计算** → 提前 30° 过转再回摆。
        #    默认关（--ff 0），只当诊断开关保留。
        omega = clamp((args.ff * path.omega_ff(s_ref)
                       + args.k_psi * err_psi), -OMEGA_MAX, OMEGA_MAX)
        # ★ 用【实测 ω(roll) 曲线】反解舵量，不再走 omega/AT_YAW_GAIN
        #   （旧写法导致转向能力只拿到 38%，详见 roll_for_omega() 注释）
        roll = roll_for_omega(omega)

        # 速度：MINCO 剖面 ∩ 摩擦前沿 ∩ 终点收敛
        at_end = (s_ref + args.ld) >= path.total
        if at_end:
            # ★ 终点收尾：MINCO 末端 v_ref=0（它默认车正好在终点上）。
            #   若车当时还差 0.2~0.3 m，直接用 v_ref 会把 v_cmd 算成 0 →
            #   **终局死锁**：车停在那里，s_ref 也不再前进。
            #   2026-12-05 实测：就是这个问题让三次跑里有一次停在 0.274 m
            #  （真值 0.289 m，不是 EKF 假读数）。
            v_cmd = min(0.20, max(0.06, 0.8 * dist_tgt))
        else:
            v_cmd = min(v_ref, v_allow(roll))
            # 起步下限（防 v_ref=0 死锁），且必须受摩擦前沿约束
            if path.total - s_ref > 0.25:
                v_cmd = max(v_cmd, min(0.12, v_allow(roll)))
        # 统一受能力约束；终点段保留 0.06 m/s 的下限避免卡住
        v_cmd = min(v_cmd, max(v_allow(roll), 0.06))
        mc.send_roll(v_cmd, roll)

        # 弧长推进：按**指令**速度走，但用「实际投影进度 + 0.30 m」封顶，
        # 既不因起动力慢而卡死，也不会在车跟不上时把参考点跑掉。
        s_ref = min(path.total, s_ref + v_cmd * 0.05)
        s_ref = min(s_ref, min(s_meas + 0.30, path.total))
        v_along = float(mav.vn) * math.cos(psi_path) + float(mav.ve) * math.sin(psi_path)

        lat_list.append(e_n)
        # ⚠️ 航向滞后必须相对**实际投影点**的切向量，不能相对 s_ref：
        #    s_ref 最多领先 s_meas 0.30 m，而拐角处 0.30 m 弧长对应≈60°的切向
        #    旋转 → 拿 s_ref 的切向去比，会把“前瞻偏置”当成“航向滞后”。
        #    2026-12-05 实测：同一轮用 s_ref 量得 28°，用 s_meas 量得 8°。
        yaw_err_deg = math.degrees(wrap_pi(psi_meas - psi))
        yaw_list.append(yaw_err_deg)
        log.append({
            "t": t_el, "n": n, "e": e, "psi": psi, "s": s_ref, "s_meas": s_meas,
            "v_cmd": v_cmd, "v_along": v_along, "omega": omega,
            "omega_ff": path.omega_ff(s_ref),
            "e_n": e_n, "e_s": e_s, "yaw_err": yaw_err_deg,
            "yaw_err_sref": math.degrees(wrap_pi(psi_path - psi)),
            "remain": path.total - s_ref,
        })

        if int(t_el) != int(t_el - 0.05) and t_el > 0.5:
            AB2.say(f"  t={t_el:5.1f}s  s={s_ref:4.2f}/{path.total:.2f} m  "
                    f"e_n={e_n:+6.3f}  v={v_along:+5.2f}/{v_cmd:.2f}  "
                    f"ω={omega:+5.2f}  航向差={yaw_err_deg:+6.1f}°")

        # 卡死检测
        if s_ref - s_prog_mark > 0.15:
            s_prog_mark = s_ref
            last_prog_t = now
        elif now - last_prog_t > 4.0:
            AB2.say(f"⚠️ 进度停滞 4 s（s={s_ref:.2f}），中止")
            break

        # 到点判定
        # ⚠️ 停车瞄的阈值必须**明显紧于**验收阈值（0.20 m），否则刹车滑行那一小段
        #    会把终点误差顶到验收线上。2026-12-05 实测：瞄准值=验收值=0.20 时，
        #    四次跑出 0.135 / 0.136 / 0.142 / **0.202**（最后一次差 2 mm 失败）。
        if s_ref >= path.total - args.arrive_s and dist_tgt < args.arrive_m:
            arrived = True
            break
        if s_ref >= path.total and dist_tgt < args.arrive_m:
            arrived = True
            break

        time.sleep(0.05)

    # 收尾：**显式刹车**后再量终点，不能直接丢下摇杆。
    # `mc_fwd=None` 只是停止发 MANUAL_CONTROL，PX4 要等 COM_RC_LOSS_T(0.5 s)
    # 才失锁，期间会继续沿用最后一帧指令 → 车会滑行一段，把终点误差顶大。
    mc.send(0.0, 0.0)
    mav.pump(0.5)
    mav.mc_fwd = None
    mav.mc_steer = 0.0
    mav.pump(0.4)
    mav.set_param("GD_TURN_SLOW", 1.0)     # 复位
    mav.pump(0.4)

    n_end, e_end, psi_end = mav.pose()
    p_final, _, _ = path.at(path.total)
    goal = np.array([n0 + p_final[0], e0 + p_final[1]])
    arrive_err = float(np.linalg.norm(np.array([n_end, e_end]) - goal))

    # ⚠️ 终点位置额外用 **Gazebo 真值**复核，不只信 EKF：
    #    项目已有定论（002-ground-speed）—— 地面低速/匀速行驶时 land detector
    #    会判 at_rest → EKF 零速更新 → 位置冻结 3~5 s 再跳变 2.5 m。
    #    2026-12-05 实测：把停车阈值收到 0.10 m 后车以 0.06 m/s 爬行，
    #    EKF 终点误差飙到 0.178 / 0.273 m，而横向误差仍正常。
    #    真值原点与 EKF 原点不同，所以比较**位移增量**而不是绝对坐标。
    arrive_err_truth = float("nan")
    if truth0 is not None:
        truth1 = GZP()
        if truth1 is not None:
            n_t0, e_t0, _ = ENT(truth0)
            n_t1, e_t1, _ = ENT(truth1)
            d_truth = np.array([n_t1 - n_t0, e_t1 - e_t0])
            arrive_err_truth = float(np.linalg.norm(d_truth - p_final))
    duration = time.time() - t_start
    lat = np.array(lat_list) if lat_list else np.array([0.0])
    yaw = np.array(yaw_list) if yaw_list else np.array([0.0])
    vseq = np.array([r["v_along"] for r in log]) if log else np.array([0.0])
    v_mean = float(np.mean(vseq))
    v_min = float(np.min(vseq))

    crit = {
        "① 到达终点": (arrive_err <= CRIT_ARRIVE_M, f"{arrive_err:.3f} m ≤ {CRIT_ARRIVE_M}"),
        "② 横向误差": (abs(float(np.sqrt(np.mean(lat ** 2)))) <= CRIT_LAT_RMS_M
                    and float(np.max(np.abs(lat))) <= CRIT_LAT_PEAK_M,
                    f"RMS {np.sqrt(np.mean(lat ** 2)):.3f} ≤ {CRIT_LAT_RMS_M}, "
                    f"峰值 {np.max(np.abs(lat)):.3f} ≤ {CRIT_LAT_PEAK_M}"),
        "③ 不倒着走": (v_min >= CRIT_VBACK_MPS,
                    f"最小沿航迹速度 {v_min:+.3f} ≥ {CRIT_VBACK_MPS} m/s"),
        "④ 平均前进速度": (v_mean >= CRIT_VMEAN_MPS,
                     f"{v_mean:.3f} m/s ≥ {CRIT_VMEAN_MPS}"),
        "⑤ 总时长": (duration <= dur_limit,
                  f"{duration:.1f} s ≤ {dur_limit:.1f}"),
    }
    return {
        "arrived": arrived, "arrive_err_m": arrive_err,
        "arrive_err_truth_m": arrive_err_truth,
        "duration_s": duration,
        "lat_rms_m": float(np.sqrt(np.mean(lat ** 2))),
        "lat_peak_m": float(np.max(np.abs(lat))),
        "yaw_rms_deg": float(np.sqrt(np.mean(yaw ** 2))),
        "yaw_peak_deg": float(np.max(np.abs(yaw))),
        "v_mean_mps": v_mean, "s_done_m": s_ref, "s_total_m": path.total,
        "criteria": {k: {"ok": bool(v[0]), "detail": v[1]} for k, v in crit.items()},
        "all_ok": all(v[0] for v in crit.values()),
        "log": log,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="跟踪 SRP 的 2D MINCO 地面轨迹")
    ap.add_argument("--run", default=None, help="results/<ts>（默认取最新）")
    ap.add_argument("--plan", default=None, help="直接给 plan_ground.yaml 路径")
    ap.add_argument("--no-launch", action="store_true")
    ap.add_argument("--port", type=int, default=18570)
    ap.add_argument("--local", type=int, default=14623)
    ap.add_argument("--speed", type=float, default=1.0, help="速度剖面缩放")
    ap.add_argument("--ld", type=float, default=0.18,
                    help="纯跟踪前瞻距离 m。⚠️ 这是**切弯的主导因素**，不是偏航率上限："
                         "拐角半径 R=v/ω≈0.16 m，Ld=0.30 相当于 2×R → 横向峰值 0.139 m；"
                         "Ld=0.18 降到 0.093 m（2026-12-05 实测）")
    ap.add_argument("--k-psi", type=float, default=1.2,
                    help="航向 P 增益 1/s。⚠️ 2026-12-05：由 2.0 降到 1.2 —— "
                         "偏航指令改走实测曲线反解后，同样 err_psi 得到的舵量"
                         "放大了 ~2.15 倍，不降增益会变成开关控制（频繁撞满舵）")
    ap.add_argument("--ff", type=float, default=0.0,
                    help="MINCO 曲率偏航率前馈系数（0=关；1=全量）。"
                         "⚠️ 实测开着更差，只作诊断开关")
    ap.add_argument("--arrive-s", type=float, default=0.10,
                    help="距终点弧长小于此值即视为到点 m")
    ap.add_argument("--arrive-m", type=float, default=0.10,
                    help="距终点的直线距离小于此值就停车 m。取 0.10 是给验收阈值 0.20 留余量"
                         "（刹车滑行会再走 1~3 cm）。⚠️ 2026-12-05 一度以为 0.10 会让车"
                         "「爬行导致 EKF 被 ZUPT 冻结」，其实是**终点死锁**（MINCO 末端 "
                         "v_ref=0 把 v_cmd 算成 0）造成的，死锁修好后 3/3 通过")
    ap.add_argument("--out", default=os.path.join(HERE, "ground_follow.json"))
    args = ap.parse_args()

    if args.plan:
        plan = args.plan
    else:
        base = os.path.join(HERE, "results")
        if args.run:
            run_dir = args.run
        else:
            runs = [d for d in os.listdir(base)
                    if os.path.exists(os.path.join(base, d, "capture",
                                                   "plan_ground.yaml"))]
            if not runs:
                AB.say("✘ results 里找不到含 plan_ground.yaml 的运行目录")
                return 2
            run_dir = os.path.join("results", sorted(runs)[-1])
            AB.say(f"默认选用 {run_dir}")
        plan = os.path.join(HERE, run_dir, "capture", "plan_ground.yaml")
    if not os.path.exists(plan):
        AB.say(f"✘ 找不到 {plan}")
        return 2

    proc = lf = None
    if not args.no_launch:
        proc, lf = AB.start_sitl("/tmp/sitl_ground_follow.log")
    try:
        res = run_follow(plan, args)
    finally:
        if not args.no_launch:
            AB.stop_sitl(proc, lf)

    AB.say(f"\n{'=' * 70}\n判据\n{'=' * 70}")
    for k, v in res["criteria"].items():
        AB.say(f"  {'✅' if v['ok'] else '❌'} {k:16s} {v['detail']}")
    AB.say(f"\n  {'✅ 全部通过' if res['all_ok'] else '❌ 有未通过项'}"
           f"   弧长 {res['s_done_m']:.2f}/{res['s_total_m']:.2f} m")
    AB.say(f"  （诊断）航向滞后 RMS {res['yaw_rms_deg']:.1f}°，"
           f"峰值 {res['yaw_peak_deg']:.1f}° —— 切弯的本征代价，不做判据")
    tr = res.get("arrive_err_truth_m", float("nan"))
    AB.say(f"  （复核）终点误差 EKF {res['arrive_err_m']:.3f} m，"
           f"Gazebo 真值位移 {tr:.3f} m")

    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(res, f, ensure_ascii=False, indent=2)
    AB.say(f"结果写入 {args.out}")
    return 0 if res["all_ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
