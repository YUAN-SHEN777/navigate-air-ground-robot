#!/usr/bin/env python3
"""
air_ground_mission.py —— P3：空地统一任务（飞过去 → 折展 → 下降 → 触地 → 开过去）

一句话
------
**从一个 NED 坐标点出发，飞到另一个 NED 点降落，再从降落点开到第三个 NED 点。**
全程一套坐标、一个脚本、无人工。

    起飞 → AIR_NAV（飞到空投点）→ FOLD（摆臂 34°）→ DESCEND（带档下降）
         → TOUCHDOWN（切 ext2，模块断桨 / 接轮）→ GROUND_NAV（纯跟踪开到地面点）

为什么说这是「统一」
--------------------
空中和地面用的是**同一个 NED 地图**，不需要中间换算：

| 阶段 | 接口 | 坐标系 |
|---|---|---|
| AIR_NAV | `SET_POSITION_TARGET_LOCAL_NED`（速度 + 偏航率） | NED |
| GROUND_NAV | `DriveController.drive_to(n, e, ψ)` | NED（同一个） |

所以 landing error 和 ground error 可以直接相加，不用做任何坐标系变换。
这一条是从 001~002 一路踩出来的：真值 ENU ↔ PX4 NED 的换算只在**读真值时**
做一次（`enu_to_ned`），控制侧永远是 NED。

复用的已验证原语
----------------
* `MavBackend`（002-ground-drive）—— 一条 UDP 链路，空中/地面共用同一个心跳
* `Recorder`、`fold_profile`（001-touchdown）—— 真值离地间隙 + 梯形摆臂曲线
* auto gear_h / switch_h —— 按实测下降率反推，不写死高度
  （折展后 PX4 失去高度控制，下降率会变，写死会让桨比模块先被切掉）

用法
    # 完整任务：飞到正北 3 m 处，落地后向东开 2 m，朝东
    GZ_PARTITION=fold python3 air_ground_mission.py \
        --air-target 3,0 --ground-target 3,2 --psi 90

    # 只看计划不连仿真
    python3 air_ground_mission.py --plan
"""

import argparse
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "002-ground-drive"))
sys.path.insert(0, os.path.join(HERE, "..", "001-touchdown"))

import drive_controller as D                                    # noqa: E402
from fold_touchdown_test import Recorder, fold_profile          # noqa: E402

# ---- PX4 模式（DO_SET_MODE = CMD 176: param1=custom_mode, param2=main, param3=sub）
M_MAIN_AUTO = 4
M_MAIN_OFFBOARD = 6
M_MAIN_POSCTL = 3
M_SUB_EXTERNAL1 = 11
M_SUB_TAKEOFF = 2
M_SUB_LAND = 6

# ---- 状态
ST_PRE, ST_TAKEOFF, ST_AIR, ST_DESCEND, ST_TOUCH, ST_GROUND, ST_DONE = range(7)
ST_NAME = {ST_PRE: "PRE", ST_TAKEOFF: "TAKEOFF", ST_AIR: "AIR_NAV",
           ST_DESCEND: "FOLD+DESCEND", ST_TOUCH: "TOUCHDOWN",
           ST_GROUND: "GROUND_NAV", ST_DONE: "DONE"}


def clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


def wrap_pi(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def ensure_mode(mav, main, sub, tag, tries=6):
    """切模式并**回读确认**

    实测 DO_SET_MODE 偶发被拒（退回 POSCTL），此时设定值全被忽略、
    机器原地悬停 —— 所以必须回读 custom_mode，不能发完就走。
    """
    for k in range(tries):
        for _ in range(20):
            mav.set_vel_ned(0.0, 0.0, 0.0)
            mav.poll()
            time.sleep(0.01)
        mav.cmd(176, 1.0, main, float(sub))
        t_end = time.time() + 0.35
        while time.time() < t_end:
            mav.set_vel_ned(0.0, 0.0, 0.0)
            mav.poll()
            time.sleep(0.02)
        cm = mav.custom_mode or 0
        if (cm >> 16) & 0xFF == main and (cm >> 24) & 0xFF == sub:
            print(f"  {tag}: custom_mode=0x{cm:08x}（第 {k + 1} 次）")
            return True
        print(f"  {tag} 被拒（现 0x{cm:08x}），重试…")
    return False


class Mission:
    def __init__(self, args):
        self.args = args
        self.mav = D.MavBackend()
        self.rec = None
        self.state = ST_PRE
        self.t0 = time.time()
        self.timeline = []
        self.log = []

        # 任务目标（NED）
        self.air = (args.air_target[0], args.air_target[1])
        self.gnd = (args.ground_target[0], args.ground_target[1])
        self.psi = math.radians(args.psi) if args.psi is not None else None

        # ---- 带速触地：进场方向 + 释放点 ----
        # 001 已验证的触地方式是【带速下降】：0.5 m/s 前飞 + 0.15 m/s 下降。
        # 落到"点"上靠的不是垂直下降，而是把起点往回退：
        #     释放点 = 落点 − 进场方向 × (进场速度 × 预计下降时间)
        # 这样下降段能一直保持前飞速度，轮子接地时已经在滚。
        self.start = (float("nan"), float("nan"))     # s_pre 里填
        self.dir = (1.0, 0.0)                          # 进场单位向量
        self.release = self.air                        # 实际下坡起点
        self._last_vh = (0.0, 0.0)                     # 贴近地面后冻结的水平速度

        # 下降/触地过程的运行量
        self.fold_sent = False
        self.fold_done = False
        self.fold_last = -1.0
        self.t_fold = None
        self.gear_sent = False
        self.t_gear = None
        self.switched = False
        self.t_switch = None
        self.hist = []                 # [(t, above)] 用于真值斜率
        self.vd_filt = abs(args.descent)
        self.landing = None
        self.ground_res = None

        # ---- 同轴记录（2026-12-06）----
        # 一次任务里同时采四路量，共用一个时钟 t0，供事后画同一时间轴：
        #   above    真值最低轮缘离地间隙（轮地接触）
        #   fold_deg link9 实测绕 x 转角（折展角，不是指令角）
        #   prop     4 桨平均指令转速（桨端输出）
        #   wheel    轮端估计线速度（dc.v；空中为 0）
        self.axis = []
        self.dc = None

    # ---------------- 工具 ----------------
    def mark(self, event):
        t = time.time() - self.t0
        self.timeline.append((t, event))
        print(f"  [{t:6.2f}s] {event}")

    def save_timeline(self):
        """存相位时间线 + 真值时间锚点（画图脚本用）"""
        import json
        try:
            os.makedirs(self.args.record_dir, exist_ok=True)
            with open(os.path.join(self.args.record_dir, "timeline.json"), "w") as f:
                json.dump(dict(t0=self.t0,
                               anchor_wall=getattr(self, "anchor_wall", None),
                               anchor_sim=getattr(self, "anchor_sim", None),
                               events=self.timeline), f, ensure_ascii=False, indent=1)
        except Exception as exc:
            print(f"  （时间线保存失败：{exc}）")

    def save_axis(self):
        """同轴四路数据落盘 axis.csv。

        ⚠️ 轮端（wheel）为什么不能在主循环里采：
            dc.drive_to() 是【阻塞】的，整个 GROUND_NAV 阶段主循环只调用一次
            handler，sample_axis() 期间一次也不会执行 —— 首版因此 wheel 全空。
            改为在这里把 ground_log.json 的 (wt, v) 线性插值到 axis 时间网格上。
        """
        # ---- 先把 ground_log 的轮速插值到主网格 ----
        wheel_ms = [float("nan")] * len(self.axis)
        try:
            import json
            gl = os.path.join(self.args.record_dir, "ground_log.json")
            if os.path.exists(gl) and self.axis:
                recs = json.load(open(gl))
                tw = [r["wt"] - self.t0 for r in recs if "wt" in r and "v" in r]
                vv = [abs(float(r["v"])) for r in recs if "wt" in r and "v" in r]
                if tw:
                    ts = [r[0] for r in self.axis]
                    wheel_ms = list(np.interp(ts, tw, vv,
                                              left=0.0, right=vv[-1]))
        except Exception as exc:
            print(f"  （轮速合并失败：{exc}）")
        # 任务最初阶段（还没到地面）保持 0，避免 left 外插
        self.axis = [(r[0], r[1], r[2], r[3], wheel_ms[i])
                     for i, r in enumerate(self.axis)]
        self._save_axis_raw()

    def _save_axis_raw(self):
        """原始落盘（无轮速合并）。

        列：t, above, fold_deg, prop_rads, wheel_ms
        t 从任务 t0 起算（与 timeline.json 的 events 同一时钟）。
        首行 '#' 注释里带 anchor_wall / anchor_sim，供离线把墙钟换成仿真时间。
        """
        if not self.axis:
            print("  （axis 无数据，跳过）")
            return
        try:
            os.makedirs(self.args.record_dir, exist_ok=True)
            path = os.path.join(self.args.record_dir, "axis.csv")
            with open(path, "w") as f:
                f.write(f"# t0={self.t0:.6f} "
                        f"anchor_wall={getattr(self, 'anchor_wall', '')} "
                        f"anchor_sim={getattr(self, 'anchor_sim', '')} "
                        f"fold_deg_cmd={self.args.fold_deg:.1f}\n")
                f.write("t,above,fold_deg,prop_rads,wheel_ms\n")
                for r in self.axis:
                    f.write("%.4f,%.4f,%.3f,%.1f,%.4f\n" % r)
            print(f"  同轴记录 → {path}（{len(self.axis)} 行）")
        except Exception as exc:
            print(f"  （axis 保存失败：{exc}）")

    def above(self):
        """真值：最低轮缘离地间隙（米）。折展后 EKF 高度不可信，必须用真值。"""
        lat = self.rec.latest() if self.rec else None
        if lat is not None and lat[2] == lat[2]:
            return lat[2]
        return -self.mav.d          # 退化：用 EKF（仅空中可用）

    def altitude(self):
        return -self.mav.d

    # ---------------- 各状态 ----------------
    def s_pre(self):
        a = self.args
        if not self.mav.wait_ready(timeout=a.wait):
            raise RuntimeError(f"SITL {a.wait:.0f} s 内未就绪")
        self.mav.set_msg_interval(32, 50)      # LOCAL_POSITION_NED
        self.mav.set_msg_interval(30, 50)      # ATTITUDE
        self.mav.pump(1.0)
        self.start = (self.mav.n, self.mav.e)
        # 进场方向 = 起飞点到落点（退化时按正北）
        dn, de = self.air[0] - self.start[0], self.air[1] - self.start[1]
        dist0 = math.hypot(dn, de)
        self.dir = (dn / dist0, de / dist0) if dist0 > 0.3 else (1.0, 0.0)
        # 预计下降时间 —— ⚠️ 用【有效】下降率，不是指令值：
        #    指令 0.15 m/s，但实测下坡 2 m 只用了 9.1~9.6 s（≈0.21 m/s）。
        #    原因：折展后 PX4 失去高度控制（CA_ROTOR* 是写死常量，不知道摆臂
        #    转了），实际下降率高于指令。拿 0.15 去算会多退 2 m，落点预测器
        #    只能靠超速抢救（实测顶到 0.76 m/s）并仍然落短 0.37 m。
        t_desc = max(0.0, (self.args.alt - self.args.cut_h)
                     / max(self.args.descent_eff, 0.03))
        back = self.args.approach_speed * t_desc
        self.release = (self.air[0] - self.dir[0] * back,
                        self.air[1] - self.dir[1] * back)
        self.mark(f"就绪：NED=({self.mav.n:+.2f},{self.mav.e:+.2f}) "
                  f"alt={self.altitude():.2f} m")
        self.mark(f"带速触地：进场 {self.args.approach_speed:.2f} m/s，"
                  f"有效下降率 {self.args.descent_eff:.2f} m/s → 预计 {t_desc:.1f} s "
                  f"→ 释放点回退 {back:.2f} m 到 "
                  f"({self.release[0]:+.2f},{self.release[1]:+.2f})")
        self.mav.cmd(176, 1.0, M_MAIN_AUTO, float(M_SUB_TAKEOFF))
        self.mav.pump(1.0)
        # ARM —— 必须重试：commander 的健康检查（EKF 初始化 / 传感器一致性）
        # 会稍晚才通过，此时发 ARM 会被
        # `Arming denied: Resolve system health failures first` 拒掉。
        # 实测同一条命令连跑两次，一次能解锁一次不能。
        ok = False
        for k in range(1, 13):
            self.mav.cmd(400, 1.0)
            self.mav.pump(1.0)
            if self.mav.armed:
                ok = True
                if k > 1:
                    print(f"  解锁成功（第 {k} 次尝试）")
                break
        if not ok:
            raise RuntimeError("解锁失败（连续 12 次被拒，检查 EKF/健康状态）")
        self.mark(f"已解锁，AUTO.TAKEOFF → {self.args.alt:.1f} m")
        self.state = ST_TAKEOFF
        self.t_state = time.time()

    def s_takeoff(self):
        self.mav.poll()          # ⚠️ 不 poll 的话 mav.d 永远是初值，高度读数为 0
        alt = self.altitude()
        if alt > 0.85 * self.args.alt:
            self.mark(f"到达高度 {alt:.2f} m，切 Offboard")
            if not ensure_mode(self.mav, M_MAIN_OFFBOARD, 0, "Offboard"):
                raise RuntimeError("无法进入 Offboard")
            self.rec = Recorder(self.args.record_dir).start()
            # 真值时间锚点：把 Gazebo 仿真时间与墙钟对齐，事后画图用
            self.anchor_wall = time.time()
            self.anchor_sim = None
            for _ in range(200):
                lat = self.rec.latest()
                if lat is not None and lat[0] is not None:
                    self.anchor_sim = lat[0]
                    self.anchor_wall = time.time()
                    break
                time.sleep(0.02)
            self.mav.mc_fwd = self.args.mc_fwd    # 默认 None = 不发摇杆
            self.state = ST_AIR
            self.t_state = time.time()
        elif time.time() - self.t_state > 20.0:
            raise RuntimeError(f"起飞超时（alt={alt:.2f}）/ "
                               f"armed={self.mav.armed} "
                               f"mode=0x{(self.mav.custom_mode or 0):08x}")
        else:
            time.sleep(0.02)

    def s_air(self):
        """飞到**释放点**：世界系速度 + 偏航率，高度保持"""
        a = self.args
        dn, de = self.release[0] - self.mav.n, self.release[1] - self.mav.e
        dist = math.hypot(dn, de)

        if dist < a.air_arrive:
            self.mark(f"到达释放点 误差 {dist:.3f} m，开始带速下降")
            self.state = ST_DESCEND
            self.t_state = time.time()
            return

        psi_des = math.atan2(de, dn)
        yaw_rate = clamp(a.k_yaw * wrap_pi(psi_des - self.mav.psi),
                         -a.yaw_max, a.yaw_max)
        v = clamp(a.k_xy * dist, 0.10, a.vmax)
        vn, ve = v * math.cos(psi_des), v * math.sin(psi_des)
        vd = clamp(a.k_z * (-a.alt - self.mav.d), -0.20, 0.20)
        self.mav.set_vel_ned(vn, ve, vd, yaw_rate)
        self.mav.poll()
        self.log.append((time.time() - self.t0, self.altitude(), dist, v))
        time.sleep(0.02)
        if time.time() - self.t_state > a.air_timeout:
            raise RuntimeError("AIR_NAV 超时")

    def s_descend(self):
        """带速下降 + 折展 + 切档 + 切 ext2（门限全部按真值下降率自适应）

        水平速度不是 0：按"落点预测"给的。任何时刻
            t_go = (above − 断桨高度) / 实测下降率
        若保持当前水平速度，t_go 后会落在哪；把这个偏差换成速度修正：
            沿进场方向  v_along = clamp(along / t_go, v_min, 1.5·v_approach)
            横向        v_lat   = clamp(lat   / t_go, ±0.3)

        ⚠️ `v_min`（默认 0.35）是【带速触地】的保障：纯 ZEM 在快要到位时会把
           沿程速度压到接近 0（实测压到 **0.13 m/s**），等于又变成了垂直砸下去。
           加上下限后触地时一定还在前飞，代价是“提前到位”会变成一点点过冲
           （实测落点 0.045 → 约 0.1 m，仍远小于 0.5 m 判据）。
        """
        a = self.args
        above = self.above()
        self.hist.append((time.time(), above))
        while len(self.hist) > 2 and time.time() - self.hist[0][0] > 0.40:
            self.hist.pop(0)
        if len(self.hist) >= 3 and (self.hist[-1][0] - self.hist[0][0]) > 0.15:
            t0h, a0h = self.hist[0]
            t1h, a1h = self.hist[-1]
            self.vd_filt = clamp((a0h - a1h) / (t1h - t0h), 0.02, 0.60)

        # ---- 水平速度：落点预测 ----
        if above > a.cut_h + 0.02:
            dn = self.air[0] - self.mav.n
            de = self.air[1] - self.mav.e
            along = dn * self.dir[0] + de * self.dir[1]      # 沿进场方向
            lat = -dn * self.dir[1] + de * self.dir[0]       # 左为正
            t_go = max(0.15, (above - a.cut_h) / max(self.vd_filt, 0.03))
            # 已越过落点就不要再往前推（否则会飞出去），否则给个下限保住前飞速度
            v_al = (clamp(along / t_go, a.v_along_min, 1.5 * a.approach_speed)
                    if along > 0.0 else 0.0)
            v_la = clamp(lat / t_go, -0.30, 0.30)
            vn = v_al * self.dir[0] - v_la * self.dir[1]
            ve = v_al * self.dir[1] + v_la * self.dir[0]
            self._last_vh = (vn, ve)
        else:
            vn, ve = self._last_vh      # 贴近地面后冻结，避免最后一下横甩

        self.mav.set_vel_ned(vn, ve, a.descent, 0.0)
        self.mav.poll()
        self.log.append((time.time() - self.t0, above, -self.mav.d,
                         self.vd_filt, math.hypot(vn, ve)))

        # ① 折展（梯形曲线，必须斜坡不能阶跃：仿真 PID 阶跃只有 289 ms）
        if (not self.fold_sent) and above <= a.fold_h:
            self.t_fold = time.time()
            self.fold_sent = True
            self.fold_last = -1.0
            self.mark(f"折展开始 above={above:.3f} m → {a.fold_deg:.0f}° "
                      f"({a.fold_s:.2f} s 梯形)")
        if self.fold_sent and not self.fold_done:
            deg = fold_profile(time.time() - self.t_fold, a.fold_deg,
                               a.fold_s, a.fold_acc, "trap")
            self.mav.cmd(187, deg / 26.0 - 1.0, 0, 0, 0, 0, 0, 1.0)
            if deg >= a.fold_deg:
                self.fold_done = True
                self.mark("折展完成")

        # ② 切档（让行程正好在断桨高度结束）
        gear_h = min(0.60, a.cut_h + a.gear_travel * self.vd_filt)
        if (not self.gear_sent) and self.fold_done and above <= gear_h:
            self.mav.cmd(187, 1.0, 0, 0, 0, 0, 0, 2.0)
            self.gear_sent = True
            self.t_gear = time.time()
            self.mark(f"切档 above={above:.3f} m（门限 {gear_h:.3f}，"
                      f"预计 {above - a.gear_travel * self.vd_filt:+.3f} m 啮合）")

        # ③ 切 ext2（桨阶段是开环的，必须贴近地面）
        sw_h = min(0.50, a.cut_h + a.switch_lead * self.vd_filt)
        if (not self.switched) and above <= sw_h:
            self.mav.cmd(176, 1.0, M_MAIN_AUTO, float(M_SUB_EXTERNAL1))
            self.switched = True
            self.t_switch = time.time()
            self.mark(f"切 ext2 above={above:.3f} m（门限 {sw_h:.3f}）")
            self.state = ST_TOUCH
            self.t_state = time.time()

        time.sleep(0.02)
        if time.time() - self.t_state > a.descend_timeout:
            raise RuntimeError(f"下降超时：above={above:.2f} "
                               f"fold={self.fold_sent} gear={self.gear_sent}")

    def s_touch(self):
        """模块接管：0.05 m 断桨、0.02 m 接轮。等它落到地面。

        ⚠️ 仍要继续发 offboard 设定值：切了 ext2 但 PX4 仍是 Offboard 模式，
           停发会被判设定值超时。实测须保持 50 Hz。
        """
        above = self.above()
        vn, ve = self._last_vh
        self.mav.set_vel_ned(vn, ve, self.args.descent, 0.0)
        self.mav.poll()          # poll 里会补 MANUAL_CONTROL
        self.log.append((time.time() - self.t0, above, -self.mav.d,
                         self.vd_filt, math.hypot(*self._last_vh)))
        if above <= 0.005:
            gz = D.gz_pose_enu()
            gz_ned = D.enu_to_ned(gz) if gz else (float("nan"),) * 3
            self.landing = dict(above=above, n=self.mav.n, e=self.mav.e,
                                gz_n=gz_ned[0], gz_e=gz_ned[1],
                                t=time.time() - self.t0)
            self.mark(f"触地 above={above:.3f} m  "
                      f"EKF=({self.mav.n:+.2f},{self.mav.e:+.2f})  "
                      f"真值=({gz_ned[0]:+.2f},{gz_ned[1]:+.2f})")
            # 不再靠摇杆回中：默认全程不发 MANUAL_CONTROL，模块的速度目标
            # 只来自我们的 trajectory_setpoint（AT_SPD_SRC=1 只在设定值不新鲜
            # 时才回退到摇杆，没发过摇杆就没有可回退的东西）。
            self.state = ST_GROUND
            self.t_state = time.time()
        elif time.time() - self.t_state > self.args.touch_timeout:
            raise RuntimeError("TOUCHDOWN 超时（模块没落地）")
        time.sleep(0.02)

    def s_ground(self):
        a = self.args
        if not getattr(self, "_ground_started", False):
            self._ground_started = True
            # 给模块一点时间完成断桨→接轮→速度环接管（触地瞬间就发指令，
            # 实测会被 touchdown 过渡态吃掉）
            self.mav.pump(1.5)
            self.mark(f"地面导航 → ({self.gnd[0]:+.2f},{self.gnd[1]:+.2f})  "
                      f"起点 EKF=({self.mav.n:+.2f},{self.mav.e:+.2f}) "
                      f"ψ={math.degrees(self.mav.psi):+.1f}°  "
                      f"mode=0x{(self.mav.custom_mode or 0):08x}")
        dc = D.DriveController(self.mav, v_cruise=a.ground_v,
                               arrive_r=a.ground_arrive)
        self.dc = dc
        # 轮行阶段主循环被 drive_to 阻塞 -> 借助 DriveController.poll()
        # 的 on_tick 钩子继续采样，保证四路量在同一时间轴上不断档。
        dc.on_tick = self.sample_axis
        res = dc.drive_to(self.gnd[0], self.gnd[1], psi=self.psi,
                          timeout=a.ground_timeout, label="地面")
        self.ground_res = res
        self.ground_log = dc.log
        self.mark(f"地面到位 err={res.err_ekf:.3f} m"
                  + (f" / 真值 {res.err_gz:.3f} m" if res.err_gz is not None else ""))
        # 单步速度指令的历史也存下来（多机调试时最有用的一路数据）
        try:
            import json
            with open(os.path.join(a.record_dir, "ground_log.json"), "w") as f:
                json.dump(dc.log, f)
        except Exception:
            pass
        self.state = ST_DONE

    # ---------------- 主循环 ----------------
    def run(self):
        handlers = {ST_PRE: self.s_pre, ST_TAKEOFF: self.s_takeoff,
                    ST_AIR: self.s_air, ST_DESCEND: self.s_descend,
                    ST_TOUCH: self.s_touch, ST_GROUND: self.s_ground}
        try:
            while self.state != ST_DONE:
                handlers[self.state]()
                self.sample_axis()
        finally:
            self.cleanup()
        return self.report()

    # 采样限流：每次要读 pose.txt(24KB)+prop.txt(8KB)，若跟着 poll() 跑满
    # 50 Hz 就是 1.6 MB/s 磁盘 IO —— 会把 _read() 的节奏拖慢、joint_state
    # 管道积压，轮行闭环直接发散（实测地面终点误差从 0.17 m 炸到 25.7 m）。
    # 10 Hz 足够刻画 0.7 s 的折展过程，且不影响控制循环。
    AXIS_HZ = 10.0

    def sample_axis(self):
        """采一行同轴数据。失败一律记 NaN，绝不抛异常打断任务。"""
        nan = float("nan")
        t = time.time() - self.t0
        if getattr(self, "_axis_last_t", -1e9) + 1.0 / self.AXIS_HZ > t:
            return
        self._axis_last_t = t
        above = fold = prop = wheel = nan
        try:
            if self.rec:
                full = self.rec.latest_full()
                if full is not None:
                    above, fold = full[2], full[3]
                pv = self.rec.latest_prop()
                if pv:
                    prop = sum(pv) / len(pv)
        except Exception:
            pass
        try:
            if self.dc is not None:
                wheel = abs(float(getattr(self.dc, "v", 0.0)))
        except Exception:
            pass
        self.axis.append((t, above, fold, prop, wheel))

    def cleanup(self):
        try:
            if self.rec:
                self.rec.stop()
        except Exception:
            pass
        try:
            on_ground = self.mav.armed and abs(-self.mav.d) < 0.15
        except Exception:
            on_ground = False
        if on_ground:
            self.mav.cmd(400, 0.0)
            self.mav.pump(0.8)
            print("  已在地面 → 直接上锁")
        else:
            # 半路失败：稳一下再降落，别让残余 offboard 设定值把机器拉起来
            self.mav.cmd(176, 1.0, M_MAIN_POSCTL, 0.0)
            self.mav.pump(0.5)
            self.mav.cmd(176, 1.0, M_MAIN_AUTO, float(M_SUB_LAND))
            self.mav.pump(6.0)
            self.mav.cmd(400, 0.0)
            self.mav.pump(1.0)
            print("  已切 Position → AUTO.LAND → 上锁")

    def report(self):
        a = self.args
        self.save_timeline()
        self.save_axis()
        print("\n" + "=" * 72)
        print("空地统一任务结果")
        print("=" * 72)
        print(f"{'时间':>8}  事件")
        for t, ev in self.timeline:
            print(f"{t:7.2f}s  {ev}")

        print(f"\n空投点目标 NED=({self.air[0]:+.2f},{self.air[1]:+.2f})")
        ok_land = True
        if self.landing:
            ln, le = self.landing["n"], self.landing["e"]
            land_err = math.hypot(ln - self.air[0], le - self.air[1])
            gn, ge = self.landing["gz_n"], self.landing["gz_e"]
            land_err_gz = (math.hypot(gn - self.air[0], ge - self.air[1])
                           if gn == gn else None)
            print(f"    实际落点（EKF）NED=({ln:+.2f},{le:+.2f})  "
                  f"误差 {land_err:.3f} m")
            if land_err_gz is not None:
                print(f"    实际落点（真值）NED=({gn:+.2f},{ge:+.2f})  "
                      f"误差 {land_err_gz:.3f} m")
            # 触地时的水平速度 —— 确认确实是「带速触地」
            near = [r for r in self.log if r[1] <= 0.15]
            if near:
                print(f"    触地附近水平速度（指令）{near[-1][4]:.2f} m/s")
            ok_land = (land_err_gz if land_err_gz is not None else land_err) \
                < a.land_tol

        ok_ground = True
        if self.ground_res:
            r = self.ground_res
            e = r.err_gz if r.err_gz is not None else r.err_ekf
            print(f"地面点目标 NED=({self.gnd[0]:+.2f},{self.gnd[1]:+.2f})  "
                  f"到位={r.arrived}  误差 {e:.3f} m"
                  + (f"  航向差 {r.yaw_err_deg:+.1f}°"
                     if r.yaw_err_deg is not None else ""))
            ok_ground = r.arrived and e < a.ground_tol
        else:
            ok_ground = False
            print("地面段未执行")

        print(f"\n判据：着陆点误差 < {a.land_tol:.2f} m"
              f" 且 地面终点误差 < {a.ground_tol:.2f} m")
        print(f"{'✅ PASS' if (ok_land and ok_ground) else '❌ FAIL'}")
        return 0 if (ok_land and ok_ground) else 1


def parse_pt(s):
    n, e = [float(x) for x in s.replace(" ", "").split(",")]
    return (n, e)


def main():
    ap = argparse.ArgumentParser(
        description="P3 空地统一任务：飞过去 → 折展 → 下降 → 触地 → 开过去（全程 NED）")
    ap.add_argument("--air-target", default="3,0", help="空投点 NED 'N,E'（米）")
    ap.add_argument("--ground-target", default="3,2", help="地面终点 NED 'N,E'（米）")
    ap.add_argument("--psi", type=float, default=90.0, help="地面终点航向（度，NED）")
    ap.add_argument("--alt", type=float, default=2.0, help="巡航高度 m")
    ap.add_argument("--vmax", type=float, default=0.5, help="空中最大速度 m/s")
    ap.add_argument("--descent", type=float, default=0.15, help="下降率 m/s")
    ap.add_argument("--descent-eff", type=float, default=0.22,
                    help="算释放点用的【有效】下降率 m/s（实测值，不是指令值："
                         "折展后 PX4 失去高度控制，实际比指令快约 1.5 倍）")
    ap.add_argument("--approach-speed", type=float, default=0.50,
                    help="下降段保持的前飞速度 m/s（带速触地，001 验证值 0.5）")
    ap.add_argument("--v-along-min", type=float, default=0.35,
                    help="触地前保底的沿程速度 m/s。纯 ZEM 会把速度压到≈0（变成"
                         "垂直砸地）；给个下限保住带速触地，代价是轻微过冲")
    ap.add_argument("--fold-deg", type=float, default=34.0)
    ap.add_argument("--fold-h", type=float, default=1.2, help="开始折展的离地高度 m")
    ap.add_argument("--fold-s", type=float, default=0.70)
    ap.add_argument("--fold-acc", type=float, default=0.25)
    ap.add_argument("--cut-h", type=float, default=0.05, help="模块断桨高度（仅判读）")
    ap.add_argument("--gear-travel", type=float, default=1.0)
    ap.add_argument("--switch-lead", type=float, default=0.25)
    ap.add_argument("--mc-fwd", type=float, default=None,
                    help="发了 MANUAL_CONTROL 的 pitch（模块换算成 v_sp）。"
                         "**默认不发**：模块的 AT_SPD_SRC=1 会在"
                         "轨迹设定值不新鲜时回退到摇杆，而摇杆会记住下降段的"
                         " 0.504 → 落地后以 0.375 m/s 自己跑掉（实测）。"
                         "垂直定点着陆不需要它；要给就显式给值。")
    # 控制增益
    ap.add_argument("--k-xy", type=float, default=1.0, help="空中位置环 P (1/s)")
    ap.add_argument("--k-yaw", type=float, default=1.2, help="空中航向环 P (1/s)")
    ap.add_argument("--k-z", type=float, default=1.0, help="空中高度环 P (1/s)")
    ap.add_argument("--yaw-max", type=float, default=0.6, help="空中偏航率上限 rad/s")
    ap.add_argument("--air-arrive", type=float, default=0.40, help="空投点到位半径 m")
    # 地面段
    ap.add_argument("--ground-v", type=float, default=0.50, help="地面巡航速度 m/s")
    ap.add_argument("--ground-arrive", type=float, default=0.15)
    ap.add_argument("--ground-timeout", type=float, default=90.0)
    # 判据
    ap.add_argument("--land-tol", type=float, default=0.50, help="着陆点误差上限 m")
    ap.add_argument("--ground-tol", type=float, default=0.30, help="地面终点误差上限 m")
    # 其它
    ap.add_argument("--wait", type=float, default=90.0)
    ap.add_argument("--air-timeout", type=float, default=60.0)
    ap.add_argument("--descend-timeout", type=float, default=60.0)
    ap.add_argument("--touch-timeout", type=float, default=20.0)
    ap.add_argument("--record-dir", default="/tmp/air_ground_rec")
    ap.add_argument("--plan", action="store_true", help="只打印任务计划")
    args = ap.parse_args()

    args.air_target = parse_pt(args.air_target)
    args.ground_target = parse_pt(args.ground_target)

    if args.plan:
        print("空地统一任务计划（全程 NED）")
        print(f"  1. 起飞到 {args.alt:.1f} m")
        print(f"  2. AIR_NAV  → 释放点（落点回退 v×t_desc），Vmax {args.vmax:.2f} m/s")
        print(f"  3. DESCEND  带速下降 {args.approach_speed:.2f} m/s + {args.descent:.2f} m/s，"
              f"折展 {args.fold_deg:.0f}° @ {args.fold_h:.2f} m")
        print(f"  4. TOUCHDOWN 模块在 {args.cut_h:.2f} m 断桨、0.02 m 接轮")
        print(f"  5. GROUND_NAV → 地面点 ({args.ground_target[0]:+.2f},"
              f"{args.ground_target[1]:+.2f})，朝 "
              + (f"{args.psi:+.0f}°" if args.psi is not None else "不限"))
        print(f"  判据：着陆 < {args.land_tol:.2f} m，地面 < {args.ground_tol:.2f} m")
        return 0

    m = Mission(args)
    try:
        return m.run()
    except Exception as exc:
        print(f"\n❌ 任务中止：{exc}")
        try:
            m.cleanup()
        except Exception:
            pass
        return 2


if __name__ == "__main__":
    sys.exit(main())
