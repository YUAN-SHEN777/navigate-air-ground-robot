#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
srp_bridge.py —— 把 SRP 轨迹变成 PX4 能执行的指令流（Stage 3 的桥）

计划文档对桥接的三条约定：

  坐标和时间  先对齐 odom 原点、航向和高度。确认规划数据处在 ENU 后，再转换到
              PX4 NED。用东、北、上三组单轴用例查符号，**相对时间从接管时刻计**。
  控制入口    普通空中段走 PX4 Offboard；地面段送 DriveController.follow()。
              联合运行时由桥接统一发布指令，**确认每阶段只有一个执行源**。
  落地参考    SRP 当前空中轨迹默认终点速度为零。以经过碰撞检查的落地末段连接到
             地面路线，显式给出带速接地条件。

⚠️ 「0.1 s × 12 步」不要当成发送周期
   上面文档里的 0.1 s 只出现在 **MPC 对照** 的语境里，指的是**前瞻窗口**
   （12 × 0.1 = 1.2 s 看向未来），与本模块下发 setpoint 的**频率**无关。
   早期版本把两者混为一谈，定成了 ctrl_hz=10 Hz，导致 MINCO 的 C² 连续被
   零阶保持成加速度阶梯（帧间 |Δa| 峰值 0.283 m/s²）。现在：
     · `ctrl_hz`  = 50 Hz（0.02 s），只由"要多少 ZOH 精度"决定
     · `preview_steps` = 60 步，仍对应 1.2 s 前瞻窗口
   两个量各自独立配置。
本模块只做"轨迹 → 指令流"这一层，**不连 PX4、不启仿真**，因此可以完全离线验收。

⚠️ 一个必须先知道的限制：
   `HybridTrajectory` 只在末尾给出 `goal_yaw`，**没有逐时刻的偏航角**。
   所以航向只能从速度方向反推（`atan2(vy, vx)`）。速度趋近 0 时方向未定义，
   必须"保持上一帧航向"。这是本模块的 `yaw_min_speed` 参数存在的原因。
"""
from __future__ import annotations

import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from trajectory import AIR, GROUND, MODE_NAME, Trajectory  # noqa: E402

# PX4 SET_POSITION_TARGET_LOCAL_NED 的 type_mask（位=1 表示忽略该量）
#   1=x 2=y 4=z | 8=vx 16=vy 32=vz | 64=ax 128=ay 256=az | 512=force | 1024=yaw 2048=yaw_rate
MASK_IGNORE_FORCE = 512
MASK_IGNORE_YAW_RATE = 2048
#: 用 位置 + 速度 + 加速度 + yaw，忽略 force 与 yaw_rate
TYPE_MASK_POS_VEL_ACC_YAW = MASK_IGNORE_FORCE | MASK_IGNORE_YAW_RATE      # = 2560
#: 只用 位置 + yaw（最保守的一档）
TYPE_MASK_POS_YAW = 0b111111000 | MASK_IGNORE_FORCE | MASK_IGNORE_YAW_RATE  # 速度/加速度全忽略

EXEC_OFFBOARD = "offboard"
EXEC_DRIVE = "drive"


def wrap_pi(a: float) -> float:
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


class Align:
    """坐标与时间对齐

    origin_enu : ENU 空间里哪一点对应 PX4 local NED 的原点（通常是接管瞬间的机体位置）
    yaw_offset : 航向偏置（rad）。NED_yaw = pi/2 - ENU_yaw + yaw_offset
    t0         : 轨迹里哪一时刻作为"接管时刻 t=0"（相对时间从接管时刻计）
    """

    def __init__(self, origin_enu=(0.0, 0.0, 0.0), yaw_offset=0.0, t0=0.0):
        self.origin_enu = np.asarray(origin_enu, dtype=float)
        self.yaw_offset = float(yaw_offset)
        self.t0 = float(t0)

    def pos_ned(self, p_enu) -> np.ndarray:
        """ENU 绝对位置 → PX4 NED 相对位置（含原点平移与航向旋转）"""
        d = np.asarray(p_enu, dtype=float) - self.origin_enu
        # 先在 ENU 平面里按 yaw_offset 旋转，再做轴映射
        c, s = math.cos(self.yaw_offset), math.sin(self.yaw_offset)
        de = c * d[0] - s * d[1]
        dn = s * d[0] + c * d[1]
        return np.array([dn, de, -d[2]])

    def vec_ned(self, v_enu) -> np.ndarray:
        """只旋转/映射，不平移（速度、加速度用）"""
        v = np.asarray(v_enu, dtype=float)
        c, s = math.cos(self.yaw_offset), math.sin(self.yaw_offset)
        ve = c * v[0] - s * v[1]
        vn = s * v[0] + c * v[1]
        return np.array([vn, ve, -v[2]])

    def yaw_ned(self, yaw_enu: float) -> float:
        return wrap_pi(math.pi / 2 - yaw_enu + self.yaw_offset)

    def __repr__(self):
        return (f"Align(origin_enu={np.round(self.origin_enu, 4).tolist()}, "
                f"yaw_offset={math.degrees(self.yaw_offset):+.2f}°, t0={self.t0:.3f}s)")


def derive_yaw_enu(traj: Trajectory, t: float, min_speed: float,
                   last: float | None, alpha: float | None = None) -> float:
    """由速度方向反推 ENU 航向（即"航迹角"）。

    这是「机头朝前」这个**控制选择**的实现，**不是物理定律**：
    多旋翼的航向与位移是解耦的，选任意航向都合法（可以侧飞）。选"朝航迹"
    的唯一理由是让**机头 / 前视传感器 / 落地后的轮子方向**都与运动方向一致。
    所以跟航迹对任何路径都成立，不需要按轨迹逐条调参。

    ⚠️ 速度趋近 0 时 atan2 的方向未定义（轨迹终点速度恒为 0，一定会触发）。
       此时保持上一帧，不能返回 0（那会让机头突然转向正北）。

    ⚠️ 反例（曾经误解）：$\\omega = v\\cdot\\kappa$（曲率→偏航率）是**差速底盘的
       非完整约束**，不能当多旋翼的物理定律去"规划"偏航率。但那只否定了用曲率
       算角速度，并没有否定"航向取航迹角"这个选择。当初把两者混为一谈，才
       错误地给空中段锁死了固定航向，实测恒定侧滑 49°。

    alpha:
        None      → 直接用本帧计算值（旧行为，噪声会直接外泄）
        (0, 1]    → 一阶低通，只朝本帧值走 alpha 的比例。
                    速度很小时 atan2 的输入全是噪声，本帧可能算出 36°→84°→36°
                    这种跳变；低通把它压成 40°→44°→44°，代价是转弯时略滞后。
    """
    v = traj.velocity(t)
    sp = float(np.linalg.norm(v[:2]))
    if sp < min_speed:
        return last if last is not None else 0.0
    raw = math.atan2(v[1], v[0])
    if alpha is None or last is None:
        return raw
    a = max(1e-6, min(1.0, float(alpha)))
    # 角度差必须走 wrap 后再加权，否则跨 ±π 时会朝错误方向绕一大圈
    return wrap_pi(last + a * wrap_pi(raw - last))


def _smoothstep(s: float) -> float:
    s = max(0.0, min(1.0, s))
    return s * s * (3.0 - 2.0 * s)


def plan_air_yaw(t_rel: float, T: float, plan: dict,
                 yaw_init_ned: float, goal_yaw_ned: float) -> float | None:
    """空中段的**显式航向计划**（NED 弧度）。返回 None 表示交给调用方按航迹角算。

    mode:
      "hold"               恒航向。initial 取 "goal_yaw"（默认）或"首帧航迹角"
      "hold_then_rotate"   先保持 initial，到 rotate_start_frac 起用
                           rotate_duration_s 平滑转到 target（默认 goal_yaw）
      "course_then_align"  【推荐】全程跟航迹角，末段 align_duration_s 内
                           平滑转到 goal_yaw。任何路径都适用，无需逐条调参。
      "velocity"           = course_then_align 但不做末段对齐（旧行为）

    ⚠️ "hold + goal_yaw"（全程锁死一个朝向）会让机头与实际运动方向长期不一致，
       实测空中段恒定侧滑 49°。它之所以曾经被选中，是因为把"$\\omega=v\\kappa$
       不适用于多旋翼"错误地理解成了"航向不能跟航迹"。
    """
    mode = (plan or {}).get("mode", "course_then_align")
    initial = (plan or {}).get("initial", "goal_yaw")
    yaw_hold = goal_yaw_ned if initial == "goal_yaw" else yaw_init_ned

    if mode in ("velocity", "course_then_align"):
        return None                      # 交给调用方用航迹角（可带末段对齐）
    if mode == "hold":
        return yaw_hold
    if mode == "hold_then_rotate":
        t0 = float(plan.get("rotate_start_frac", 0.70)) * T
        dur = max(float(plan.get("rotate_duration_s", 3.0)), 1e-6)
        tgt = (goal_yaw_ned if plan.get("target", "goal_yaw") == "goal_yaw"
               else yaw_init_ned)
        if t_rel <= t0:
            return yaw_hold
        s = _smoothstep((t_rel - t0) / dur)
        return wrap_pi(yaw_hold + wrap_pi(tgt - yaw_hold) * s)
    raise ValueError(f"未知的空中航向计划 mode={mode!r}")


def build_stream(traj: Trajectory, ctrl_hz: float = 50.0,
                 align: Align | None = None,
                 yaw_min_speed: float = 0.10,
                 yaw_rate_max=None,
                 yaw_plan: dict | None = None) -> dict:
    """把轨迹展开成定频指令流。

    ⚠️ 航向（yaw）的三件事，全是实测踩出来的：
     1) `HybridTrajectory` 只有末尾的 `goal_yaw`，**没有逐时刻航向**，
        所以只能从速度方向 `atan2(vy, vx)` 反推。
     2) 垂直爬升时水平速度只有 ~3 cm/s，方向是纯噪声（实测在 +51°/-130° 之间
        来回翻转）。所以低于 `yaw_min_speed` 必须**保持上一帧**。
     3) 即便扣掉噪声，速度方向的角速率也可能超过底盘能力：地面 L 型拐角处
        速度降到 0.26 m/s、方向 0.4 s 内扫过 60°，折算 **175°/s**，
        而差速底盘的实测上限只有 ~34°/s。
        SRP 并不约束航向，**桥接有权自己选一个可行的航向剖面**，
        所以这里做速率限幅，并把"限幅前的需求值"作为诊断量保留下来。

    返回 {"rows": [...], "switches": [...], "align": ..., "meta": {...}}

    `yaw_rate_max` 可以是单个标量，也可以是 {执行源: 上限} 的字典——
    因为差速底盘（drive，实测 W_TRUE_MAX=0.6 rad/s）和多旋翼（offboard）的
    转向能力不是一个量级，一刀切会把地面段卡得太死或把空中段放得太宽。
    """
    dt = 1.0 / float(ctrl_hz)
    T = traj.total_duration - (align.t0 if align else 0.0)
    if T <= 0:
        raise ValueError("轨迹剩余时长为 0，无法生成指令流")
    n = int(math.floor(T / dt)) + 1

    def rate_cap_for(executor: str) -> float | None:
        if yaw_rate_max is None:
            return None
        if isinstance(yaw_rate_max, dict):
            v = yaw_rate_max.get(executor)
            return None if v is None else float(v)
        return float(yaw_rate_max)

    rows = []
    last_yaw_enu = None
    yaw_ned_lim = None
    prev_target = None

    # ---------------- 空中航向计划（预计算整条序列） ----------------
    goal_yaw_ned = (align.yaw_ned(traj.goal_yaw) if align
                    else wrap_pi(math.pi / 2 - traj.goal_yaw))
    air_plan = (yaw_plan or {}).get("air", {"mode": "course_then_align"})
    air_mode = air_plan.get("mode", "course_then_align")
    yaw_ned_sched = None
    yaw_init_ned = goal_yaw_ned
    if air_mode in ("hold", "hold_then_rotate"):
        # 接管航向：取轨迹里第一个"真正在动"的样本的方向；找不到就用 goal_yaw
        t_scan = (align.t0 if align else 0.0)
        for j in range(n):
            vv = traj.velocity(min(t_scan + j * dt, T + t_scan))
            if float(np.linalg.norm(vv[:2])) > yaw_min_speed:
                e = math.atan2(vv[1], vv[0])
                yaw_init_ned = (align.yaw_ned(e) if align
                                else wrap_pi(math.pi / 2 - e))
                break
        yaw_ned_sched = [
            plan_air_yaw(min(i * dt, T), T, air_plan, yaw_init_ned, goal_yaw_ned)
            for i in range(n)
        ]

    # course_then_align / velocity：航迹角由循环内逐帧派生（含低通），
    # 但在轨迹末尾 align_duration_s 内平滑转到 goal_yaw ——
    # 落地后车轮要按 goal_yaw 方向开走，机头必须此刻就对齐。
    course_alpha = float(air_plan.get("course_alpha", 0.25))
    align_dur = (float(air_plan.get("align_duration_s", 0.0))
                 if air_mode == "course_then_align" else 0.0)
    t_align_start = (T - align_dur) if align_dur > 0.0 else None
    align_start_yaw = None

    # ⚠️ 预置航迹角初值：起飞阶段水平速度常低于 yaw_min_speed，此时
    #    derive_yaw_enu 会退回 0.0（ENU 正东）= NED +90°，低通再把它慢慢拉回
    #    真实航迹角 —— 实测前 0.85 s 一直撞 1.0 rad/s 限幅，前 3 s 平均侧滑 46.5°。
    #    所以先扫出第一个"真正在动"的样本作为初值，和 hold 模式的 t_scan 同理。
    if air_mode in ("course_then_align", "velocity"):
        t_scan = (align.t0 if align else 0.0)
        for j in range(n):
            vv = traj.velocity(min(t_scan + j * dt, T + t_scan))
            if float(np.linalg.norm(vv[:2])) > yaw_min_speed:
                last_yaw_enu = math.atan2(vv[1], vv[0])
                break

    for k in range(n):
        t_rel = min(k * dt, T)
        t_traj = t_rel + (align.t0 if align else 0.0)
        idx, _tau = traj.locate(t_traj)
        piece = traj.pieces[idx]
        mode = int(piece.mode)

        p_enu = traj.position(t_traj)
        v_enu = traj.velocity(t_traj)
        a_enu = traj.acceleration(t_traj)

        # ---- 航向目标：全程跟航迹角，末段对齐 goal_yaw ----
        # 「航向=航迹」是控制选择而非物理约束（多旋翼可侧飞），但它对任何路径
        # 都成立，不需要逐条轨迹调参；末段对齐则是任务需求（落地后要开走）。
        if mode == AIR and yaw_ned_sched is not None:
            yaw_ned_target = yaw_ned_sched[k]
            yaw_source = "schedule"
        elif mode == AIR and t_align_start is not None and t_rel >= t_align_start:
            # 用进入末段那一刻的**已限幅输出**作为起点，保证与前一帧连续
            if align_start_yaw is None:
                align_start_yaw = (yaw_ned_lim if yaw_ned_lim is not None
                                   else goal_yaw_ned)
            s = _smoothstep((t_rel - t_align_start) / max(align_dur, 1e-6))
            yaw_ned_target = wrap_pi(align_start_yaw
                                     + wrap_pi(goal_yaw_ned - align_start_yaw) * s)
            yaw_source = "align"
        else:
            # 空中用低通压 atan2 噪声；地面是差速底盘，航向必须严格跟切向，
            # 不能有额外滞后（否则轮子横拖），所以地面保持不平滑。
            alpha = course_alpha if mode == AIR else None
            yaw_enu = derive_yaw_enu(traj, t_traj, yaw_min_speed, last_yaw_enu, alpha)
            last_yaw_enu = yaw_enu
            yaw_ned_target = (align.yaw_ned(yaw_enu) if align
                              else wrap_pi(math.pi / 2 - yaw_enu))
            yaw_source = "course" if mode == AIR else "velocity"

        # 速率限幅：需求值单独留档，用于判断"路径是否超出底盘能力"
        #
        # ⚠️ “需求”必须是【未限幅目标自身的差分】，不能拿“目标−已限幅值”去算：
        #    限幅后目标一旦滞后，这个差值会被持续放大，实测把 2.6 rad/s 的
        #    真实转弯需求报成了 11.7 rad/s。
        executor = EXEC_OFFBOARD if mode == AIR else EXEC_DRIVE
        cap_this = rate_cap_for(executor)
        rate_cap = (cap_this * dt) if cap_this else None
        if prev_target is None:
            rate_demand = 0.0
        else:
            rate_demand = wrap_pi(yaw_ned_target - prev_target) / dt
        prev_target = yaw_ned_target

        if yaw_ned_lim is None:
            yaw_ned_lim = yaw_ned_target
            rate_actual = 0.0
        else:
            delta = wrap_pi(yaw_ned_target - yaw_ned_lim)
            if rate_cap is not None:
                delta = max(-rate_cap, min(rate_cap, delta))
                yaw_ned_lim = wrap_pi(yaw_ned_lim + delta)
                rate_actual = delta / dt
            else:
                yaw_ned_lim = yaw_ned_target
                rate_actual = rate_demand

        rows.append({
            "k": k,
            "t": round(t_rel, 6),
            "piece": idx,
            "mode": mode,
            "mode_name": MODE_NAME.get(mode, str(mode)),
            "executor": executor,
            "p_ned": (align.pos_ned(p_enu) if align else
                      np.array([p_enu[1], p_enu[0], -p_enu[2]])),
            "v_ned": (align.vec_ned(v_enu) if align else
                      np.array([v_enu[1], v_enu[0], -v_enu[2]])),
            "a_ned": (align.vec_ned(a_enu) if align else
                      np.array([a_enu[1], a_enu[0], -a_enu[2]])),
            "yaw_ned": yaw_ned_lim,
            "yaw_rate": rate_actual,
            "yaw_rate_demand": rate_demand,
            "yaw_rate_cap": cap_this,
            "yaw_source": yaw_source,
            "v_body": float(np.linalg.norm(v_enu)),
        })

    # 执行源切换点
    switches = []
    for k in range(1, len(rows)):
        if rows[k]["executor"] != rows[k - 1]["executor"]:
            switches.append({
                "t": rows[k]["t"],
                "from": rows[k - 1]["executor"],
                "to": rows[k]["executor"],
                "from_mode": rows[k - 1]["mode_name"],
                "to_mode": rows[k]["mode_name"],
                "height_m": round(float(rows[k]["p_ned"][2] * -1), 3),   # NED d → 高度
                "speed_mps": round(float(np.linalg.norm(rows[k]["v_ned"])), 3),
            })

    # goal_yaw 与末段**飞行方向**是否一致（SRP 的 goal_yaw 来自发点时给的四元数，
    # 可能和末段运动方向冲突）。⚠️ 必须用"航迹角"而不是"输出的 yaw"：
    # course_then_align 会把输出 yaw 精确对齐到 goal_yaw，若拿它来比，冲突度
    # 恒为 0，反而把"落地瞬间存在横向速度"这个真问题掩盖掉。
    goal_yaw_ned = (align.yaw_ned(traj.goal_yaw) if align
                    else wrap_pi(math.pi / 2 - traj.goal_yaw))
    final_course = None
    for _k in range(len(rows) - 1, -1, -1):
        _v = rows[_k]["v_ned"]
        if float(np.linalg.norm(_v[:2])) > yaw_min_speed:      # 速度趋零时 atan2 无意义
            final_course = math.atan2(float(_v[1]), float(_v[0]))
            break
    if final_course is None:
        final_course = float(rows[-1]["yaw_ned"])
    d = wrap_pi(goal_yaw_ned - final_course)

    return {
        "rows": rows,
        "switches": switches,
        "align": align,
        "meta": {
            "ctrl_hz": ctrl_hz,
            "dt_s": round(dt, 6),
            "n_samples": len(rows),
            "t_total_s": round(T, 4),
            "plan_id": traj.plan_id,
            "land_at_goal": bool(traj.land_at_goal),
            "goal_yaw_deg": round(math.degrees(traj.goal_yaw), 2),
            "goal_yaw_ned_deg": round(math.degrees(goal_yaw_ned), 2),
            "final_course_ned_deg": round(math.degrees(final_course), 2),
            "final_yaw_ned_deg": round(math.degrees(rows[-1]["yaw_ned"]), 2),
            "goal_yaw_conflict_deg": round(math.degrees(d), 2),
            "yaw_min_speed_mps": yaw_min_speed,
            "yaw_rate_max": yaw_rate_max,
            "air_yaw_plan": air_plan,
            "air_yaw_init_deg": round(math.degrees(yaw_init_ned), 2),
        },
    }


def preview(stream: dict, k0: int, steps: int = 60) -> list[dict]:
    """从第 k0 帧起取未来 steps 步。

    默认 60 步 @50 Hz = 1.2 s 前瞻（旧版 12 步 @10 Hz 也是 1.2 s）。
    """
    return stream["rows"][k0:k0 + steps]


def setpoint_message_args(row: dict) -> dict:
    """把一行指令流翻译成 MAVLink set_position_target_local_ned 的参数

    返回可直接喂给 pymavlink 的字段；type_mask 用 位置+速度+加速度+yaw。
    """
    p, v, a = row["p_ned"], row["v_ned"], row["a_ned"]
    return {
        "coordinate_frame": 1,                      # MAV_FRAME_LOCAL_NED
        "type_mask": TYPE_MASK_POS_VEL_ACC_YAW,
        "x": float(p[0]), "y": float(p[1]), "z": float(p[2]),
        "vx": float(v[0]), "vy": float(v[1]), "vz": float(v[2]),
        "afx": float(a[0]), "afy": float(a[1]), "afz": float(a[2]),
        "yaw": float(row["yaw_ned"]), "yaw_rate": 0.0,
    }


# ------------------------------------------------------------------ 验收判据
def check_stream(stream: dict, traj: Trajectory, *, ctrl_hz: float,
                 v_max: float, a_max: float, yaw_rate_max: float,
                 tol_step: float = 1e-6, tol_roundtrip_m: float = 0.02,
                 align: Align | None = None,
                 csv_roundtrip_error: float | None = None) -> dict:
    """桥接指令流的离线验收。返回可直接 json.dump 的 dict。"""
    items = []
    notes = []
    rows = stream["rows"]
    dt = 1.0 / ctrl_hz

    def add(ok, name, detail=""):
        items.append({"ok": bool(ok), "name": name, "detail": detail})

    # ① 时间轴
    ts = np.array([r["t"] for r in rows])
    d = np.diff(ts)
    ok_dt = bool(len(d) == 0 or np.all(np.abs(d - dt) < max(tol_step, 1e-4)))
    add(ts[0] == 0.0 and np.all(d > 0) and ok_dt, "① 时间轴",
        f"{len(ts)} 帧，t∈[0, {ts[-1]:.3f}] s，步长 {dt:.4f} s"
        + ("" if ok_dt else f"（异常步长 {np.abs(d - dt).max():.2e} s）"))
    add(ts[-1] >= (traj.total_duration - (align.t0 if align else 0.0)) - dt * 1.01,
        "① 覆盖完整时长",
        f"末帧 {ts[-1]:.3f}s ≥ 轨迹剩余 "
        f"{traj.total_duration - (align.t0 if align else 0.0):.3f}s − 1 步")

    # ② 连续性（相邻帧差不应超过理论上界）
    P = np.array([r["p_ned"] for r in rows])
    V = np.array([r["v_ned"] for r in rows])
    dp = np.linalg.norm(np.diff(P, axis=0), axis=1) if len(P) > 1 else np.array([0.0])
    dv = np.linalg.norm(np.diff(V, axis=0), axis=1) if len(V) > 1 else np.array([0.0])
    # 位置步长上界：v_max*dt + 0.5*a_max*dt²（再留 50% 余量）
    p_bound = (v_max * dt + 0.5 * a_max * dt * dt) * 1.5
    vv = np.linalg.norm(V, axis=1)
    add(float(dp.max()) <= p_bound, "② 位置步长合理",
        f"最大 {dp.max() * 1000:.1f} mm ≤ 上界 {p_bound * 1000:.1f} mm")
    v_bound = a_max * dt * 2.0 + 1e-6
    add(float(dv.max()) <= v_bound, "② 速度步长合理",
        f"最大 {dv.max() * 1000:.2f} mm/s ≤ 上界 {v_bound * 1000:.1f} mm/s")

    # ③ PX4 限幅
    A = np.array([r["a_ned"] for r in rows])
    aa = np.linalg.norm(A, axis=1)
    yr = np.abs(np.array([r["yaw_rate"] for r in rows]))
    yrd = np.abs(np.array([r.get("yaw_rate_demand", r["yaw_rate"]) for r in rows]))

    def _cap_of(r) -> float:
        c = r.get("yaw_rate_cap")
        if c is not None:
            return float(c)
        if isinstance(yaw_rate_max, dict):
            return float(max(yaw_rate_max.values()))
        return float(yaw_rate_max)

    caps = np.array([_cap_of(r) for r in rows], dtype=float)
    add(float(vv.max()) <= v_max, "③ 速度限幅",
        f"峰值 {vv.max():.3f} m/s ≤ {v_max} m/s")
    add(float(aa.max()) <= a_max, "③ 加速度限幅",
        f"峰值 {aa.max():.3f} m/s² ≤ {a_max} m/s²")

    # 按执行源分别给上限：差速底盘和多旋翼的转向能力不是一个量级
    cap_txt = ("、".join(f"{k}={v}" for k, v in yaw_rate_max.items())
               if isinstance(yaw_rate_max, dict) else f"{yaw_rate_max}")
    add(bool(np.all(yr <= caps + 1e-9)), "③ 偏航率限幅",
        f"实际峰值 {yr.max():.3f} rad/s，逐帧上限（{cap_txt}），已限幅")

    # 需求值超限 = 路径本身要求的转向快于载具能力，必须报出来而不是悄悄裁掉
    over = yrd > caps + 1e-9
    if over.any():
        idx = np.where(over)[0]
        k = int(np.argmax(yrd))
        worst_cap = caps[k]
        notes.append(
            f"航向需求速率峰值 {yrd[k]:.3f} rad/s @ t={rows[k]['t']:.2f}s "
            f"（{rows[k]['executor']}，上限 {worst_cap}）→ 已限幅；"
            f"{len(idx)}/{len(yrd)} 帧超限。"
            + ("地面段出现这种情况说明路径拐角快于差速底盘能力，"
               "过弯会打滑、轮速里程计在此段时间不可信。"
               if any(rows[i]["executor"] == EXEC_DRIVE for i in idx) else
               "空中段多半是垂直爬升时水平速度趋零导致方向噪声，已由 yaw_min_speed 抑制。"))

    # ④ 执行源唯一
    execs = {r["executor"] for r in rows}
    add(execs <= {EXEC_OFFBOARD, EXEC_DRIVE}, "④ 执行源合法",
        f"出现过的执行源：{sorted(execs)}")
    add(all(r["executor"] == (EXEC_OFFBOARD if r["mode"] == AIR else EXEC_DRIVE)
            for r in rows), "④ 执行源与模式一致",
        "AIR→offboard / GROUND→drive 逐帧一致")

    # ⑤ 回采一致性（用导出的 CSV 反算，验证落盘格式不丢信息）
    if csv_roundtrip_error is None:
        add(True, "⑤ 回采一致性", "未执行（未传 csv_roundtrip_error）")
    else:
        add(csv_roundtrip_error <= tol_roundtrip_m, "⑤ 回采一致性",
            f"CSV 往返最大偏差 {csv_roundtrip_error * 1000:.3f} mm "
            f"≤ {tol_roundtrip_m * 1000:.0f} mm")

    # ⑥ 落地末段
    if traj.land_at_goal:
        end_speed = float(np.linalg.norm(V[-1]))
        if end_speed < 0.02:
            notes.append(f"端点速度 {end_speed:.3f} m/s ≈ 0：这是 SRP 的默认行为。"
                         f"带速接地需要由落地末段单独生成，不能直接用这条轨迹的结尾。")
            add(True, "⑥ 落地末段", "已识别：终点速度为 0，需要追加带速接地末段")
        else:
            add(True, "⑥ 落地末段", f"终点速度 {end_speed:.3f} m/s，非零")
    else:
        add(True, "⑥ 落地末段", "本条轨迹不落地（land_at_goal=False），跳过")

    # goal_yaw 与末段实际航向的冲突（SRP 的 goal_yaw 来自发点四元数，可能和运动方向矛盾）
    m = stream["meta"]
    conflict = abs(float(m.get("goal_yaw_conflict_deg", 0.0)))
    if conflict > 15.0:
        notes.append(
            f"goal_yaw 与末段飞行方向相差 {conflict:.1f}°"
            f"（goal_yaw={m.get('goal_yaw_ned_deg')}° vs 末段航迹 "
            f"{m.get('final_course_ned_deg')}°；输出 yaw 末帧 = "
            f"{m.get('final_yaw_ned_deg')}°）。"
            f"course_then_align 会把机头平滑转到 goal_yaw，但转的这段时间机头与"
            f"实际飞行方向不一致，末段会带横向速度分量。")

    ok = all(it["ok"] for it in items)
    return {
        "ok": ok,
        "items": items,
        "notes": notes,
        "meta": stream["meta"],
        "switches": stream["switches"],
        "metrics": {
            "max_speed_mps": round(float(vv.max()), 4),
            "max_acc_mps2": round(float(aa.max()), 4),
            "max_yaw_rate_rad_s": round(float(yr.max()), 4),
            "max_step_mm": round(float(dp.max()) * 1000, 3),
        },
    }


# ------------------------------------------------------------------ IO
STREAM_COLUMNS = ["t", "k", "piece", "mode", "executor",
                  "pn", "pe", "pd", "vn", "ve", "vd", "an", "ae", "ad",
                  "yaw_ned", "yaw_rate", "v_body"]


def write_stream_csv(stream: dict, path: str):
    with open(path, "w", encoding="utf-8") as f:
        f.write(",".join(STREAM_COLUMNS) + "\n")
        for r in stream["rows"]:
            f.write(f"{r['t']:.4f},{r['k']},{r['piece']},{r['mode']},{r['executor']},"
                    f"{r['p_ned'][0]:.6f},{r['p_ned'][1]:.6f},{r['p_ned'][2]:.6f},"
                    f"{r['v_ned'][0]:.6f},{r['v_ned'][1]:.6f},{r['v_ned'][2]:.6f},"
                    f"{r['a_ned'][0]:.6f},{r['a_ned'][1]:.6f},{r['a_ned'][2]:.6f},"
                    f"{r['yaw_ned']:.6f},{r['yaw_rate']:.6f},{r['v_body']:.6f}\n")


def read_stream_csv(path: str) -> list[dict]:
    out = []
    with open(path, encoding="utf-8") as f:
        head = f.readline().strip().split(",")
        idx = {k: i for i, k in enumerate(head)}
        for line in f:
            c = line.strip().split(",")
            if len(c) < len(head):
                continue
            out.append({
                "t": float(c[idx["t"]]),
                "p_ned": np.array([float(c[idx["pn"]]), float(c[idx["pe"]]),
                                   float(c[idx["pd"]])]),
                "v_ned": np.array([float(c[idx["vn"]]), float(c[idx["ve"]]),
                                   float(c[idx["vd"]])]),
                "executor": c[idx["executor"]],
            })
    return out


def roundtrip_error(rows: list[dict], traj: Trajectory, align: Align | None,
                    ) -> float:
    """从 CSV 读回的位置 vs 解析轨迹再算一遍的位置，最大偏差（m）"""
    worst = 0.0
    for r in rows:
        t_traj = r["t"] + (align.t0 if align else 0.0)
        p = traj.position(t_traj)
        want = align.pos_ned(p) if align else np.array([p[1], p[0], -p[2]])
        worst = max(worst, float(np.linalg.norm(r["p_ned"] - want)))
    return worst


def _demo():
    """自测：用合成轨迹验证对齐、航向推导、执行源切换

    夹具要点（踩过坑）：地面段与空中段必须在边界处**位置和速度都接上**，
    否则会出现凭空跳变，看起来像"检查器误报"，其实是夹具本身不连续。
      地面段 t∈[0,2]  x = 0.0 + 0.5t   z = 0.1           → 终点 x=1.0, v=(0.5,0,0)
      空中段 t∈[0,2]  x = 1.0 + 0.5t   z = 0.1 + 0.1t²   → 起点 x=1.0, v=(0.5,0,0)
    另设一个"故意断开"用例（空中段 z 速度起点直接给 0.5）证明检查器抓得住。
    """
    from trajectory import Piece
    print("=== srp_bridge 自测 ===")

    # 对齐：原点平移 + 航向旋转
    al = Align(origin_enu=(1.0, 0.0, 0.0), yaw_offset=0.0, t0=0.0)
    got = al.pos_ned(np.array([1.0, 2.0, 0.5]))
    assert np.allclose(got, [2.0, 0.0, -0.5]), got
    print(f"  原点平移: ENU(1,2,0.5) → NED {np.round(got, 3)}  ✅")

    # 东向速度 → NED 的 e
    gv = al.vec_ned(np.array([1.0, 0.0, 0.0]))
    assert np.allclose(gv, [0.0, 1.0, 0.0]), gv
    print(f"  东向速度 → NED {np.round(gv, 3)}  ✅")

    # 航向：ENU 朝东(yaw=0) → NED yaw=+90°
    assert abs(al.yaw_ned(0.0) - math.pi / 2) < 1e-9
    print(f"  ENU yaw=0 → NED yaw={math.degrees(al.yaw_ned(0.0)):.1f}°  ✅")

    def make(broken: bool) -> Trajectory:
        g = Piece(mode=GROUND, dimensions=2, duration=2.0, fixed_z=0.1,
                  coeffs=_vec(0.0, 0.5) + _vec(0.0, 0.0))
        zc1 = 0.5 if broken else 0.0          # 断开用例：z 速度从 0.5 起跳
        zc2 = 0.0 if broken else 0.1
        a = Piece(mode=AIR, dimensions=3, duration=2.0, fixed_z=0.1,
                  coeffs=_vec(1.0, 0.5) + _vec(0.0, 0.0) + [0.1, zc1, zc2, 0.0, 0.0, 0.0])
        return Trajectory(plan_id=99, pieces=[g, a], land_at_goal=True)

    ok_all = True
    for name, broken, want in (("连续（地面→空中）", False, True),
                               ("故意断开（z 速度跳变）", True, False)):
        print(f"\n  ##### {name}（期望{'通过' if want else '不通过'}）#####")
        tr = make(broken)
        st = build_stream(tr, ctrl_hz=10.0, align=Align(), yaw_rate_max=2.0,
                          yaw_plan={"air": {"mode": "hold", "initial": "goal_yaw"}})
        nsw = len(st["switches"])
        print(f"  指令流 {st['meta']['n_samples']} 帧，切换点 {nsw} 个"
              + (f"：{st['switches'][0]['from']}→{st['switches'][0]['to']} "
                 f"@ t={st['switches'][0]['t']:.1f}s" if nsw else ""))
        res = check_stream(st, tr, ctrl_hz=10.0, v_max=1.0, a_max=2.0,
                           yaw_rate_max=2.0, align=Align())
        for it in res["items"]:
            print(f"    {'✅' if it['ok'] else '❌'} {it['name']:<20}{it['detail']}")
        if nsw != 1:
            print(f"    ⚠️ 切换点应为 1 个，实际 {nsw}")
            ok_all = False
        if res["ok"] != want:
            print(f"    ⚠️ 检查器行为异常：期望 {want} 实际 {res['ok']}")
            ok_all = False
        ok_all = ok_all and (res["ok"] == want)

    print(f"\n自测结论：{'✅ 对齐与检查器行为均正确' if ok_all else '❌ 有问题'}")
    return 0 if ok_all else 1


def _vec(c0, c1):
    """一元五次系数：[c0, c1, 0, 0, 0, 0]"""
    return [c0, c1, 0.0, 0.0, 0.0, 0.0]


if __name__ == "__main__":
    sys.exit(_demo())
