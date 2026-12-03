#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""touchdown.py —— 给 SRP 空中轨迹追加「带速触地」末段（Stage 4）

## 为什么需要

SRP 的空中轨迹终点是**悬停在目标航路点**（终点速度恒为 0），实测轨迹末段
高度甚至是**单调上升**的（目标 z=1.5，它一路爬到 1.5 m 停下）。
而地面在 0.095 m，所以还需要下降 1.3 m，且触地时要有前进速度。

P4 验收口径（来自 SRP_PX4_Integration_and_P4_Plan.docx）：
  · 触地水平速度        0.36 m/s
  · 轮缘法向接近速度   ≤0.08 m/s（轻触地，冲击可控）

## 一个必须先解决的物理约束

若落地段两端垂直速度都取 0（从悬停开始、以 −0.08 触地），5 次多项式下
平均下降只有约 0.04 m/s，降 1.3 m 需要 33 s —— 不可行。
所以下降剖面必须「**先快后慢**」，拆成两段：

    段 A（下降主体）: vz   0     → −v_fast     （默认 −0.40 m/s），两端 az=0
    段 B（触地缓冲）: vz −v_fast → −v_normal   （默认 −0.08 m/s），两端 az=0

水平方向贯穿两段：v 从 0 加速到 `target_h_speed`，两端 a=0。

## 落点

两种口径：
  ① 自包含（默认）：落点 = 轨迹终点沿**末段航向**延伸 D 米，D 由多项式积分得出。
     通用、可离线验收，不依赖外部任务决策。
  ② P4 语义：在 config 里给 `landing_point: [x, y]`（ENU），落点就是它。
     此时末段航向改为「轨迹终点 → 落点」的方向。

## 每轴用 5 次多项式

两端各约束 p / v / a 共 6 个条件，恰好唯一确定 5 次多项式：
    f(t) = c0 + c1 t + c2 t² + c3 t³ + c4 t⁴ + c5 t⁵
    c0 = p0, c1 = v0, c2 = a0/2
    余下 c3..c5 由 f(T)=p1, f'(T)=v1, f''(T)=a1 解 3×3 线性方程组。
"""
from __future__ import annotations

import math

import numpy as np

from trajectory import Piece


def quintic_coeffs(p0: float, v0: float, a0: float,
                   p1: float, v1: float, a1: float, T: float) -> np.ndarray:
    """5 次多项式系数 c0..c5（升幂），满足两端 p/v/a 共 6 个约束。"""
    if T <= 0:
        raise ValueError("时长必须为正")
    c0, c1, c2 = float(p0), float(v0), float(a0) / 2.0
    # 余项（扣掉前 3 项在 T 处的贡献）
    R = p1 - (c0 + c1 * T + c2 * T * T)
    V = v1 - (c1 + 2.0 * c2 * T)
    A = a1 - 2.0 * c2
    # 未知量 [c3, c4, c5]，方程：
    #   c3 T³ +  c4 T⁴ +  c5 T⁵ = R
    #  3c3 T² + 4c4 T³ + 5c5 T⁴ = V
    #  6c3 T  +12c4 T² +20c5 T³ = A
    M = np.array([[T ** 3, T ** 4, T ** 5],
                  [3 * T ** 2, 4 * T ** 3, 5 * T ** 4],
                  [6 * T, 12 * T ** 2, 20 * T ** 3]], dtype=float)
    c345 = np.linalg.solve(M, np.array([R, V, A], dtype=float))
    return np.array([c0, c1, c2, c345[0], c345[1], c345[2]], dtype=float)


def plan_touchdown(p_end: np.ndarray, v_end: np.ndarray, course_enu: float,
                   td: dict, fixed_z_ground: float = 0.095) -> dict:
    """生成带速触地段。

    ⚠️ 位移是**自由边界条件**，不能用多项式反算：给定两端 p/v/a 后，$p_1$ 必须
       由我们指定，否则 6 个约束里有一个是恒等式。所以高度行程和水平位移都是
       显式输入（`cushion_height_m` / `horizontal_distance_m`）。

    参数
    ----
    p_end : (3,) 空中轨迹终点（ENU）
    v_end : (3,) 空中轨迹终点速度（ENU），通常接近 0
    course_enu : 水平航向（ENU 弧度）
    td : config 的 touchdown 段
    """
    t_h = float(td.get("target_h_speed_mps", 0.36))
    v_n = float(td.get("max_normal_speed_mps", 0.08))
    v_fast = float(td.get("descent_speed_mps", 0.40))
    ground = float(td.get("ground_height_m", fixed_z_ground))
    T_a = float(td.get("descent_duration_s", 5.6))
    T_b = float(td.get("cushion_duration_s", 0.8))
    span_b = float(td.get("cushion_height_m", 0.19))

    if not (0.0 < v_n < v_fast):
        raise ValueError(f"需要 0 < max_normal_speed({v_n}) < descent_speed({v_fast})")
    if T_a <= 0 or T_b <= 0:
        raise ValueError("两段时长都必须为正")

    z0 = float(p_end[2])
    dz = z0 - ground
    if dz <= 0.0:
        raise ValueError(f"轨迹终点高度 {z0:.3f} m 不高于地面 {ground:.3f} m")
    if span_b >= dz:
        raise ValueError(
            f"触地缓冲高度 {span_b:.3f} m 已超过总下降高度 {dz:.3f} m；"
            f"请减小 cushion_height_m")
    z_hand = ground + span_b

    # 水平：段 A 从 0 加速到 v_h_a_end，段 B 收到 t_h（触地瞬间仍有前进速度）
    v_h_a_end = float(td.get("handover_h_speed_mps", 1.5 * t_h))
    v_h_a_end = max(v_h_a_end, t_h)
    # 按"平均速度 × 时长"估算两段各自的水平位移
    w_a = 0.5 * v_h_a_end * T_a
    w_b = 0.5 * (v_h_a_end + t_h) * T_b
    w_sum = w_a + w_b

    # ⚠️ 水平位移必须与速度剖面自洽：若给定值明显小于 w_sum，5 次多项式只能
    # 「先倒退再前进」来同时满足 v(0)=0、v(T)=t_h 和很小的 Δp——实测出现过
    # x 从 4.700 → 4.669 回退、v_h 先从 0 掉到 0.002 再爬升。所以：
    #   · 不配置 horizontal_distance_m → 直接用 w_sum（自洽）
    #   · 配置了但 < 0.95*w_sum      → 直接报错，而不是默默生成一条倒退轨迹
    d_cfg = td.get("horizontal_distance_m")
    if d_cfg is None or float(d_cfg) <= 0.0:
        d_total = w_sum
    else:
        d_total = float(d_cfg)
        if d_total < 0.95 * w_sum:
            raise ValueError(
                f"horizontal_distance_m={d_total:.3f} m 与速度剖面不自洽："
                f"v_h 从 0 加速到 {v_h_a_end:.2f} m/s、再收到 {t_h:.2f} m/s，"
                f"两段共需水平位移 ≥ {w_sum:.3f} m（否则轨迹会先倒退再前进）。\n"
                f"请增大 horizontal_distance_m、或缩短 descent_duration_s / "
                f"cushion_duration_s、或降低 handover_h_speed_mps")
    d_a = d_total * w_a / w_sum
    d_b = d_total - d_a

    # ---- 落点 ----
    lp = td.get("landing_point")
    if lp is not None:
        landing_xy = np.array([float(lp[0]), float(lp[1])], dtype=float)
        course_enu = math.atan2(landing_xy[1] - p_end[1], landing_xy[0] - p_end[0])
        d_total = float(np.linalg.norm(landing_xy - np.asarray(p_end[:2], dtype=float)))
        if d_total < 0.95 * w_sum:
            raise ValueError(
                f"落点到轨迹终点的距离只有 {d_total:.3f} m，不足以在这个时长里"
                f"把水平速度从 0 加速到 {v_h_a_end:.2f} m/s 再收到 {t_h:.2f} m/s"
                f"（至少需要 {w_sum:.3f} m）。请缩短两段时长或降低 handover_h_speed_mps")
        d_a = d_total * w_a / w_sum
        d_b = d_total - d_a
    else:
        cs0, sn0 = math.cos(course_enu), math.sin(course_enu)
        landing_xy = np.asarray(p_end[:2], dtype=float) + d_total * np.array([cs0, sn0])

    cs, sn = math.cos(course_enu), math.sin(course_enu)

    # ---- 组装两段 Piece（axis-major: x, y, z 各 6 个系数）----
    pieces = []
    segs = (
        # T, z_start, z_stop, vz_start, vz_stop, d_h, v_h_start, v_h_end
        (T_a, z0, z_hand, 0.0, -v_fast, d_a, 0.0, v_h_a_end),
        (T_b, z_hand, ground, -v_fast, -v_n, d_b, v_h_a_end, t_h),
    )
    x_cur = float(p_end[0])
    y_cur = float(p_end[1])
    for (T, z_s, z_e, vz_s, vz_e, dh, vh_s, vh_e) in segs:
        cx = quintic_coeffs(x_cur, vh_s * cs, 0.0,
                            x_cur + dh * cs, vh_e * cs, 0.0, T)
        cy = quintic_coeffs(y_cur, vh_s * sn, 0.0,
                            y_cur + dh * sn, vh_e * sn, 0.0, T)
        # vz_s / vz_e 已是 ENU 垂向速度（下降为负），不要再取负号
        cz = quintic_coeffs(z_s, vz_s, 0.0, z_e, vz_e, 0.0, T)
        pieces.append(Piece(mode=1, dimensions=3, duration=T, fixed_z=0.0,
                            coeffs=np.concatenate([cx, cy, cz]).tolist()))
        x_cur += dh * cs
        y_cur += dh * sn

    return {
        "pieces": pieces,
        "meta": {
            "course_enu_deg": round(math.degrees(course_enu), 2),
            "landing_enu": [round(float(landing_xy[0]), 4), round(float(landing_xy[1]), 4)],
            "start_height_m": round(z0, 4),
            "handover_height_m": round(z_hand, 4),
            "horizontal_distance_m": round(d_total, 4),
            "horizontal_split_m": [round(d_a, 4), round(d_b, 4)],
            "descent_span_a_m": round(z0 - z_hand, 4),
            "descent_span_b_m": round(span_b, 4),
            "target_h_speed_mps": t_h,
            "handover_h_speed_mps": round(v_h_a_end, 4),
            "max_normal_speed_mps": v_n,
            "descent_speed_mps": v_fast,
            "duration_s": round(T_a + T_b, 3),
            "self_contained": lp is None,
        },
    }


def check_touchdown(pieces, td: dict, ground_z: float | None = None,
                    tol: float = 1e-6) -> dict:
    """验收带速触地段：连续性、末端速度、单调性、高度。"""
    items = []

    def add(ok, name, detail):
        items.append({"ok": bool(ok), "name": name, "detail": detail})

    if not pieces:
        add(False, "① 段非空", "没有生成任何段")
        return {"ok": False, "items": items}

    # ① 位置/速度/加速度连续性
    pos_gap = vel_gap = acc_gap = 0.0
    for i in range(len(pieces) - 1):
        a, b = pieces[i], pieces[i + 1]
        pa, pb = a.position(a.duration), b.position(0.0)
        va, vb = a.velocity(a.duration), b.velocity(0.0)
        aa, ab = a.acceleration(a.duration), b.acceleration(0.0)
        pos_gap = max(pos_gap, float(np.linalg.norm(np.asarray(pa) - np.asarray(pb))))
        vel_gap = max(vel_gap, float(np.linalg.norm(np.asarray(va) - np.asarray(vb))))
        acc_gap = max(acc_gap, float(np.linalg.norm(np.asarray(aa) - np.asarray(ab))))
    add(pos_gap <= tol, "① 段间位置连续", f"最大跳变 {pos_gap:.3e} m")
    add(vel_gap <= tol, "② 段间速度连续", f"最大跳变 {vel_gap:.3e} m/s")
    add(acc_gap <= max(tol, 1e-4), "③ 段间加速度连续", f"最大跳变 {acc_gap:.3e} m/s²")

    last = pieces[-1]
    T_end = sum(p.duration for p in pieces)
    v_end = np.asarray(last.velocity(last.duration), dtype=float)
    p_end = np.asarray(last.position(last.duration), dtype=float)
    v_h = float(np.linalg.norm(v_end[:2]))

    t_h = float(td.get("target_h_speed_mps", 0.36))
    v_n = float(td.get("max_normal_speed_mps", 0.08))
    g = float(td.get("ground_height_m", 0.095)) if ground_z is None else float(ground_z)

    add(abs(v_h - t_h) <= max(tol, 0.02), "④ 触地水平速度",
        f"{v_h:.4f} m/s（目标 {t_h}）")
    add(v_end[2] <= 0.0 and abs(v_end[2]) <= v_n + 1e-6, "⑤ 触地法向速度",
        f"{v_end[2]:+.4f} m/s（要求 −{v_n} ≤ v ≤ 0）")
    add(abs(float(p_end[2]) - g) <= max(tol, 1e-3), "⑥ 触地高度",
        f"{p_end[2]:.4f} m（地面 {g}）")

    # ⑦ 垂向速度不得为正（全程下降，不能先上升）
    zs, vz_max = [], -1e9
    for pc in pieces:
        for t in np.linspace(0.0, pc.duration, 200):
            zs.append(float(pc.position(t)[2]))
            vz_max = max(vz_max, float(pc.velocity(t)[2]))
    add(vz_max <= 1e-6, "⑦ 全程只降不升", f"垂向速度最大 {vz_max:+.4f} m/s")
    d = np.diff(zs)
    # 高度在下降 → diff 为负，这是正常的；"回升"看的是正的 diff
    rise = float(d.max()) if len(d) else 0.0
    add(rise <= 1e-6, "⑧ 高度单调不增",
        f"最大回升 {max(rise, 0.0):.3e} m，累计下降 {float(-d.min()) if len(d) else 0.0:.3f} m")

    # ⑨ 法向速度峰值（P4 只约束触地瞬间，这里额外给峰值供参考）
    vz_peak = 0.0
    for pc in pieces:
        for t in np.linspace(0.0, pc.duration, 200):
            vz_peak = max(vz_peak, abs(float(pc.velocity(t)[2])))
    add(True, "⑨ 法向速度峰值（参考，非判据）",
        f"{vz_peak:.4f} m/s @ 下降主体段")

    add(True, "⑩ 时长", f"{T_end:.3f} s（{len(pieces)} 段）")

    return {"ok": all(it["ok"] for it in items), "items": items}


def sample(pieces, dt: float = 0.02) -> list[dict]:
    """采样成与 srp_bridge 一致的指令行（ENU）。"""
    rows = []
    t = 0.0
    for pc in pieces:
        n = int(round(pc.duration / dt))
        for i in range(n):
            tt = i * dt
            p = np.asarray(pc.position(tt), dtype=float)
            v = np.asarray(pc.velocity(tt), dtype=float)
            a = np.asarray(pc.acceleration(tt), dtype=float)
            rows.append({"t": t + tt, "p_enu": p, "v_enu": v, "a_enu": a})
        t += n * dt
    last = pieces[-1]
    rows.append({"t": t, "p_enu": np.asarray(last.position(last.duration), dtype=float),
                 "v_enu": np.asarray(last.velocity(last.duration), dtype=float),
                 "a_enu": np.asarray(last.acceleration(last.duration), dtype=float)})
    return rows
