#!/usr/bin/env python3
"""
pose_compare.py —— 位姿源对比：Gazebo 真值 / EKF / 轮式里程计

同一次行驶，三路数据同时录下来，然后按**真值累计路程**切片对比：

| 位姿源 | 数据来源 |
|---|---|
| 真值 | `/world/airground/pose/info`（后台录制） |
| 轮式里程计 | `/airground/joint_state` 的四个轮速，离线积分（ODOM_SCALE / ODOM_SKID） |
| EKF | 控制日志里的 `LOCAL_POSITION_NED`（每拍一条） |

为什么要这么比
--------------
EKF 在地面依赖 GPS/气压/加速度计，轮式里程计是一路**完全独立**的短时源。
两者误差特性不同：EKF 有跳变但有绝对观测纠正，里程计平滑但**误差单调累积**。
闭环该用哪个、什么时候切换，得先知道两者在 5 m / 10 m 尺度上各漂多少。

对齐方法（关键）
----------------
Gazebo 真值是**仿真时间戳**，控制日志是**墙钟**，两者差一个常量。做法：
先取 `off0 = tp[0] − wt_start`，再在 ±5 s 内以 5 ms 步长搜索，使
`median(|EKF位置 − 真值位置(插值)|)` 最小。EKF 本身有几厘米误差，所以这个
对齐精度约 ±5 mm（0.5 m/s 下 5 ms ⇒ 2.5 mm）。

用法
----
    # 沿当前航向开 10 m，在 5 m / 10 m 处切片对比
    GZ_PARTITION=fold python3 pose_compare.py

    # 指定里程与巡航速度
    GZ_PARTITION=fold python3 pose_compare.py --dist 10 --v 0.5

    # 只做离线分析（已有 /tmp/pose_compare/{pose,joint}.txt）
    python3 pose_compare.py --analyze-only
"""

import argparse
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import drive_controller as D                                    # noqa: E402
from ground_calib import (Rec, SIDE9, SIDE10, WHEEL_R,          # noqa: E402
                          WHEEL_TRACK, parse_joint, parse_pose, yaw_unwrap)


# ---------------------------------------------------------------- 离线积分
def build_odom(tj, wj, seed_enu, scale, skid, wheel_r, track, sides):
    """轮速序列 → 里程计轨迹（ENU）：→ (t[], x[], y[], psi[])

    积分方式与 `drive_controller.OdometryBackend` 完全一致（中点法），
    这样这里量出来的漂移就是那个后端真实会有的漂移。
    """
    n = min([len(tj)] + [len(wj[k]) for k in sides[0] + sides[1]])
    x, y, psi = seed_enu
    T, X, Y, P = [], [], [], []
    prev = None
    for i in range(n):
        vr = 0.5 * sum(wj[k][i] for k in sides[0]) * wheel_r * scale
        vl = 0.5 * sum(wj[k][i] for k in sides[1]) * wheel_r * scale
        v = 0.5 * (vr + vl)
        w = (vr - vl) / track * skid
        t = tj[i]
        if prev is not None:
            dt = t - prev
            if 0.0 < dt < 0.5:
                psi2 = psi + w * dt
                mid = 0.5 * (psi + psi2)
                x += v * math.cos(mid) * dt
                y += v * math.sin(mid) * dt
                psi = psi2
        prev = t
        T.append(t)
        X.append(x)
        Y.append(y)
        P.append(psi)
    return (np.array(T), np.array(X), np.array(Y), np.array(P))


def align_offset(t_ekf, x_ekf, y_ekf, tp, xp, yp, off0, span=5.0, step=0.005):
    """搜索时差 off，约定 **t_truth = t_wall + off**（off 为负的大数）

    使 EKF 与真值的中位位置偏差最小。
    """
    best_off, best_d = off0, float("inf")
    for off in np.arange(off0 - span, off0 + span + 1e-9, step):
        tx = t_ekf + off
        if tx.min() < tp[0] or tx.max() > tp[-1]:
            continue
        xi = np.interp(tx, tp, xp)
        yi = np.interp(tx, tp, yp)
        d = float(np.median(np.hypot(xi - x_ekf, yi - y_ekf)))
        if d < best_d:
            best_off, best_d = off, d
    return best_off, best_d


def analyse(outdir, t_wall_start, marks, scale, skid):
    tp, xp, yp, yawp = parse_pose(os.path.join(outdir, "pose.txt"))
    if not tp:
        print("❌ 没录到 pose，无法分析")
        return None
    tj, wj = parse_joint(os.path.join(outdir, "joint.txt"))
    if not tj or not all(n in wj for n in SIDE9 + SIDE10):
        print("❌ 没录到完整轮速，无法积分里程计")
        return None

    tp = np.array(tp)
    xp = np.array(xp)
    yp = np.array(yp)
    yawu = np.array(yaw_unwrap(list(yawp)))
    ds = np.hypot(np.diff(xp), np.diff(yp))
    S = np.concatenate([[0.0], np.cumsum(ds)])        # 真值累计路程

    # 里程计：用真值起点做种子（只比"之后怎么漂"，不比初始对齐）
    seed = (float(xp[0]), float(yp[0]), float(yawu[0]))
    to, xo, yo, po = build_odom(tj, wj, seed, scale, skid,
                                WHEEL_R, WHEEL_TRACK, (SIDE9, SIDE10))

    print(f"录到 真值 {len(tp)} 帧 / 轮速 {len(tj)} 帧   "
          f"全程 {S[-1]:.2f} m   时长 {tp[-1] - tp[0]:.1f} s")
    return dict(tp=tp, xp=xp, yp=yp, yaw=yawu, S=S,
                to=to, xo=xo, yo=yo, po=po, t_wall_start=t_wall_start)


def report(data, log, marks):
    tp, xp, yp, yawu, S = (data[k] for k in ("tp", "xp", "yp", "yaw", "S"))
    to, xo, yo, po = (data[k] for k in ("to", "xo", "yo", "po"))

    # ---- EKF 轨迹（日志里是 NED，转 ENU）----
    log = [r for r in log if "wt" in r]
    if not log:
        print("❌ 日志里没有 EKF 位置")
        return None
    t_ekf = np.array([r["wt"] for r in log])
    x_ekf = np.array([r["e"] for r in log])          # ENU x = NED east
    y_ekf = np.array([r["n"] for r in log])          # ENU y = NED north
    psi_ekf = np.array([math.pi / 2 - r["psi"] for r in log])   # NED → ENU

    off0 = tp[0] - data["t_wall_start"]
    off, resid = align_offset(t_ekf, x_ekf, y_ekf, tp, xp, yp, off0)
    print(f"时间对齐：t_真值 = t_墙钟 {off:+.3f} s，"
          f"EKF 与真值中位偏差 {resid * 100:.1f} cm")

    # ---- 按真值路程切片 ----
    rows = []
    for m in marks:
        if m > S[-1] + 0.5:
            continue
        i = int(np.searchsorted(S, min(m, S[-1])))
        i = min(i, len(tp) - 1)
        tm = tp[i]
        gx, gy, gyaw = xp[i], yp[i], yawu[i]

        ex = float(np.interp(tm - off, t_ekf, x_ekf))
        ey = float(np.interp(tm - off, t_ekf, y_ekf))
        eyaw = float(np.interp(tm - off, t_ekf, psi_ekf))

        ox = float(np.interp(tm, to, xo))
        oy = float(np.interp(tm, to, yo))
        oyaw = float(np.interp(tm, to, po))

        # 真值当时的行进方向 → 把误差拆成「沿程 / 横切」
        #   沿程大 ⇒ 尺子不准（scale）
        #   横切大 ⇒ 航向不正（初始对齐 / yaw 增益）
        # ⚠️ 末帧可能已经停车（Δ位置=0）→ 必须往回找最后一个**非退化**段，
        #    否则方向向量为零，沿/横会被算成 0.000/0.000（踩过）
        k = i
        ux = uy = 0.0
        while k >= 1:
            ux, uy = xp[k] - xp[k - 1], yp[k] - yp[k - 1]
            if math.hypot(ux, uy) > 1e-6:
                break
            k -= 1
        nrm = math.hypot(ux, uy) or 1.0
        ux, uy = ux / nrm, uy / nrm

        def split(px, py):
            dx, dy = px - gx, py - gy
            return dx * ux + dy * uy, -dx * uy + dy * ux     # 左为正

        al_e, ct_e = split(ex, ey)
        al_o, ct_o = split(ox, oy)

        rows.append(dict(s=float(S[i]),
                         err_ekf=math.hypot(ex - gx, ey - gy),
                         err_odom=math.hypot(ox - gx, oy - gy),
                         al_ekf=al_e, ct_ekf=ct_e,
                         al_odom=al_o, ct_odom=ct_o,
                         yaw_ekf=D.wrap_pi(eyaw - gyaw),
                         yaw_odom=D.wrap_pi(oyaw - gyaw)))

    # ---- 打印 ----
    print("\n" + "=" * 88)
    print("位姿源漂移对比（误差 = 该时刻位置与真值的水平距离）")
    print("=" * 88)
    print(f"{'真值路程':>10}{'EKF误差':>10}{'里程计':>10}{'倍数':>7}"
          f"{'EKF 沿/横':>17}{'里程计 沿/横':>17}{'航向 EKF/里程计':>18}")
    for r in rows:
        ratio = r["err_odom"] / r["err_ekf"] if r["err_ekf"] > 1e-6 else float("inf")
        print(f"{r['s']:9.2f} m{r['err_ekf']:9.3f} m{r['err_odom']:9.3f} m"
              f"{ratio:6.1f}x"
              f"   {r['al_ekf']:+6.3f}/{r['ct_ekf']:+6.3f}"
              f"   {r['al_odom']:+6.3f}/{r['ct_odom']:+6.3f}"
              f"   {math.degrees(r['yaw_ekf']):+6.1f}°/{math.degrees(r['yaw_odom']):+6.1f}°")
    print("沿=前进方向偏差（正=跑过头）  横=左侧偏差（正=偏左）")

    if rows:
        a, b = rows[0], rows[-1]
        print("\n沿程增长率：EKF "
              f"{(b['err_ekf'] - a['err_ekf']) / max(0.1, b['s'] - a['s']) * 100:.2f} %/m，"
              f"里程计 "
              f"{(b['err_odom'] - a['err_odom']) / max(0.1, b['s'] - a['s']) * 100:.2f} %/m")
    return dict(rows=rows, off=off, resid=resid,
                t_ekf=t_ekf, x_ekf=x_ekf, y_ekf=y_ekf, psi_ekf=psi_ekf)


def vwrap(a):
    """numpy 版本的 wrap_pi"""
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


# ---------------------------------------------------------------- 画图
def plot(data, rep, path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.font_manager as fm
        import matplotlib.pyplot as plt
        have = {f.name for f in fm.fontManager.ttflist}
        for cand in ("Noto Sans CJK SC", "Noto Sans CJK HK", "Noto Sans CJK JP",
                     "WenQuanYi Zen Hei", "Droid Sans Fallback", "AR PL UMing CN"):
            if cand in have:
                matplotlib.rcParams["font.sans-serif"] = [cand]
                break
        matplotlib.rcParams["axes.unicode_minus"] = False
    except Exception as exc:                        # pragma: no cover
        print(f"（跳过画图：{exc}）")
        return

    tp, xp, yp, S = data["tp"], data["xp"], data["yp"], data["S"]
    to, xo, yo = data["to"], data["xo"], data["yo"]
    off = rep["off"]
    t_ekf = rep["t_ekf"] + off          # 墙钟 → 仿真时

    fig, ax = plt.subplots(1, 3, figsize=(16, 5))

    ax[0].plot(xp, yp, "k-", lw=2.2, label="真值")
    ax[0].plot(rep["x_ekf"], rep["y_ekf"], "C0--", lw=1.4, label="EKF")
    ax[0].plot(xo, yo, "C3-.", lw=1.4, label="轮式里程计")
    ax[0].set_xlabel("East (m)")
    ax[0].set_ylabel("North (m)")
    ax[0].set_title("XY 轨迹（ENU）")
    ax[0].axis("equal")
    ax[0].grid(alpha=0.3)
    ax[0].legend()

    ex = np.interp(t_ekf, tp, xp)
    ey = np.interp(t_ekf, tp, yp)
    d_ekf = np.hypot(rep["x_ekf"] - ex, rep["y_ekf"] - ey)
    ax[1].plot(t_ekf - tp[0], d_ekf, "C0--", label="EKF")
    ox = np.interp(tp, to, xo)
    oy = np.interp(tp, to, yo)
    ax[1].plot(tp - tp[0], np.hypot(ox - xp, oy - yp), "C3-.", label="轮式里程计")
    for m in [r["s"] for r in rep["rows"]]:
        ax[1].axvline(float(np.interp(m, S, tp - tp[0])), color="0.7", ls=":", lw=1)
    ax[1].set_xlabel("t (s)")
    ax[1].set_ylabel("位置误差 (m)")
    ax[1].set_title("位置误差 vs 时间（竖线=切片点）")
    ax[1].grid(alpha=0.3)
    ax[1].legend()

    ax[2].plot(S, np.degrees(vwrap(
        np.interp(tp, to, data["po"]) - data["yaw"])), "C3-.", label="轮式里程计")
    yaw_true_at_ekf = np.interp(t_ekf, tp, data["yaw"])
    ax[2].plot(np.interp(t_ekf, tp, S),
               np.degrees(vwrap(rep["psi_ekf"] - yaw_true_at_ekf)),
               "C0--", label="EKF")
    ax[2].set_xlabel("真值路程 (m)")
    ax[2].set_ylabel("航向误差 (°)")
    ax[2].set_title("航向误差 vs 路程")
    ax[2].grid(alpha=0.3)
    ax[2].legend()

    fig.tight_layout()
    fig.savefig(path, dpi=110)
    print(f"图已保存 {path}")


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description="位姿源对比：真值 / EKF / 轮式里程计")
    ap.add_argument("--dist", type=float, default=10.0,
                    help="沿当前航向开多远（米，默认 10）")
    ap.add_argument("--v", type=float, default=0.5, help="巡航速度 m/s")
    ap.add_argument("--marks", default=None,
                    help="切片路程（米，逗号分隔）；默认 5 与 dist")
    ap.add_argument("--scale", type=float, default=D.ODOM_SCALE)
    ap.add_argument("--skid", type=float, default=D.ODOM_SKID)
    ap.add_argument("--arm-deg", type=float, default=34.0)
    ap.add_argument("--out", default="/tmp/pose_compare")
    ap.add_argument("--png", default=os.path.join(HERE, "pose_compare.png"))
    ap.add_argument("--json", default="/tmp/pose_compare.json")
    ap.add_argument("--analyze-only", action="store_true",
                    help="不跑仿真，直接用 --out / --json 里的数据重新分析")
    args = ap.parse_args()

    marks = ([float(x) for x in args.marks.split(",")] if args.marks
             else [args.dist / 2, args.dist])

    if args.analyze_only:
        with open(args.json) as f:
            meta = json.load(f)
        data = analyse(args.out, meta["t_wall_start"], marks,
                       args.scale, args.skid)
        if data is None:
            return 1
        rep = report(data, meta["log"], marks)
        if rep is None:
            return 1
        plot(data, rep, args.png)
        return 0

    mav = D.MavBackend()
    rec = None
    log = []
    t_wall_start = None
    try:
        print("进入地面模式…")
        D.enter_ground_mode(mav, arm_deg=args.arm_deg)
        mav.pump(0.5)

        n0, e0, p0 = mav.pose()
        tgt = (n0 + args.dist * math.cos(p0), e0 + args.dist * math.sin(p0))
        print(f"起点 NED=({n0:+.2f},{e0:+.2f}) ψ={math.degrees(p0):+.1f}°  "
              f"→ 目标 ({tgt[0]:+.2f},{tgt[1]:+.2f})")

        t_wall_start = time.time()
        rec = Rec(args.out)                     # 录真值 pose + joint_state

        dc = D.DriveController(mav, v_cruise=args.v, arrive_r=0.12)
        print(f"开始行驶 {args.dist:.1f} m @ {args.v:.2f} m/s…")
        res = dc.follow([tgt], timeout=args.dist / max(0.15, args.v) * 6 + 20)[0]
        log = dc.log
        print(f"  {'到位' if res.arrived else '⚠️超时'}  "
              f"耗时 {res.time_to:.1f} s  真值终点误差 "
              f"{'n/a' if res.err_gz is None else f'{res.err_gz:.3f} m'}")
        mav.pump(1.0)

    finally:
        if rec:
            rec.stop()
        mav.cmd(400, 0.0)
        mav.pump(0.8)

    t_parse = time.time()
    data = analyse(args.out, t_wall_start, marks, args.scale, args.skid)
    if data is None:
        return 1
    rep = report(data, log, marks)
    if rep is None:
        return 1
    plot(data, rep, args.png)

    with open(args.json, "w") as f:
        json.dump(dict(args=vars(args), t_wall_start=t_wall_start,
                       rows=rep["rows"], off=rep["off"], log=log), f,
                  ensure_ascii=False, indent=1)
    print(f"数据已保存 {args.json}（分析耗时 {time.time() - t_parse:.1f} s）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
