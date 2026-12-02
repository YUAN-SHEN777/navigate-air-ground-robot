#!/usr/bin/env python3
"""
plot_mission.py —— 把一次空地统一任务画成四联图（高度 / 位移 / 速度 / 加速度）

数据全部来自 **Gazebo 真值**（`Recorder` 录的 `/world/airground/pose/info`），
不用 EKF —— 折展后 EKF 的高度会跳（见 `docs/阶段汇报` 的问题 2），
只有真值能说清「到底飞成什么样」。

四段相位用底色区分：
    空中（起飞 + 空中导航） / 折展+下降（切换段） / 触地（切换段） / 地面

用法
    python3 plot_mission.py [--dir /tmp/ag_reg_rec_1] [-o mission.png]
"""

import argparse
import json
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


# ---------------------------------------------------------------- 解析真值
def parse_pose_xyz(path):
    """→ t[], x_enu[], y_enu[], z_up[], yaw_enu[]

    取 `airground_0`（= base_link，canonical link）。⚠️ canonical link 在
    pose/info 里可能没有 position（实测过），所以名字匹配要放宽。
    """
    txt = open(path, errors="ignore").read()
    T, X, Y, Z, YAW = [], [], [], [], []
    for ch in re.split(r"\nheader \{", "\n" + txt)[1:]:
        m = re.search(r"stamp\s*\{\s*sec:\s*(-?\d+)\s*nsec:\s*(-?\d+)", ch)
        if not m:
            continue
        # ⚠️ 一条 pose/info 里有十几个 link，必须遍历找模型根节点；
        #    只取第一个 pose 会匹配到别的 link（踩过，结果一帧都选不到）
        b = None
        for pm in re.finditer(r"\npose \{\s*name:\s*\"([^\"]+)\"(.*?)\n\}", ch, re.S):
            if pm.group(1).startswith("airground"):
                b = pm.group(2)
                break
        if b is None:
            continue

        def g(sec, key):
            s = re.search(sec + r"\s*\{(.*?)\}", b, re.S)
            if not s:
                return None
            mm = re.search(key + r":\s*(-?[\d.eE+\-]+)", s.group(1))
            return float(mm.group(1)) if mm else None

        x, y, z = g("position", "x"), g("position", "y"), g("position", "z")
        qx, qy, qz, qw = (g("orientation", k) for k in ("x", "y", "z", "w"))
        if None in (x, y, z, qw):
            continue
        T.append(int(m.group(1)) + int(m.group(2)) * 1e-9)
        X.append(x)
        Y.append(y)
        Z.append(z)
        YAW.append(math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
    return (np.array(T), np.array(X), np.array(Y), np.array(Z), np.array(YAW))


def smooth(a, win):
    """居中滑动平均（够用，避免引入 scipy 依赖）"""
    if win <= 1 or len(a) < win:
        return a
    k = np.ones(win) / win
    pad = np.r_[np.full(win // 2, a[0]), a, np.full(win // 2, a[-1])]
    return np.convolve(pad, k, mode="valid")[:len(a)]


# ---------------------------------------------------------------- 相位
PHASES = [
    ("空中（起飞 + 空中导航）", "#4C9BE8", ("解锁", "切 ext2")),
    ("折展 + 下降", "#F0A93B", ("折展开始", "切 ext2")),
    ("触地", "#D9534F", ("切 ext2", "触地")),
    ("地面导航", "#5CB85C", ("触地", "地面到位")),
]


def find(events, key, default=None):
    for t, ev in events:
        if key in ev:
            return t
    return default


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", default="/tmp/ag_reg_rec_1", help="录制目录")
    ap.add_argument("-o", "--out",
                    default=os.path.join(HERE, "mission_profile.png"))
    args = ap.parse_args()

    pose = os.path.join(args.dir, "pose.txt")
    tl_path = os.path.join(args.dir, "timeline.json")
    if not os.path.exists(pose) or not os.path.exists(tl_path):
        print(f"❌ 缺数据：{pose} 或 {tl_path}")
        return 1

    t, x_e, y_e, z_u, yaw_e = parse_pose_xyz(pose)
    meta = json.load(open(tl_path))
    events = [(float(a), b) for a, b in meta["events"]]
    t0 = meta["t0"]
    aw, asim = meta.get("anchor_wall"), meta.get("anchor_sim")
    if aw is None or asim is None:
        print("⚠️ 没有时间锚点，用录制起始时刻近似对齐")
        off = t[0] - t0
    else:
        off = asim - (aw - t0)

    # 真值 → NED，时间 → 相对任务起点
    tr = t - off
    n, e = y_e, x_e
    # 高度基准：用**落地后**的机体系高度当地面（录制首帧时已经在空中了，
    # 拿 z[0] 当零位会把整条曲线压成一条直线）
    z0 = float(np.median(z_u[-30:]))
    alt = z_u - z0

    # 相位边界（相对任务起点）
    t_arm = find(events, "解锁", 0.0)
    t_air = find(events, "切 Offboard", t_arm)
    t_fold = find(events, "折展开始", t_air)
    t_ext2 = find(events, "切 ext2", t_fold)
    # ⚠️ 不能用 "触地"：第一条事件是「带速触地：进场 0.50 m/s…」，会被误匹配，
    #    触地点会落到 t≈1.8 s（那时还在原点），后面所有相对量全错（踩过）
    t_touch = find(events, "触地 above", t_ext2)
    t_ground = find(events, "地面导航", t_touch)
    t_end = find(events, "地面到位", tr[-1])

    # 速度 / 加速度（真值差分 + 平滑）
    dt = np.gradient(tr)
    dt[dt <= 0] = np.median(dt[dt > 0])
    vn = smooth(np.gradient(n, tr), 9)
    ve = smooth(np.gradient(e, tr), 9)
    vz = smooth(np.gradient(alt, tr), 9)
    an = smooth(np.gradient(vn, tr), 15)
    ae = smooth(np.gradient(ve, tr), 15)
    az = smooth(np.gradient(vz, tr), 15)
    vh = np.hypot(vn, ve)
    dist = np.concatenate([[0], np.cumsum(np.hypot(np.diff(n), np.diff(e)))])

    # ---------------- 画图 ----------------
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.font_manager as fm
    import matplotlib.pyplot as plt
    have = {f.name for f in fm.fontManager.ttflist}
    for cand in ("Noto Sans CJK SC", "Noto Sans CJK JP", "Noto Sans CJK HK",
                 "WenQuanYi Zen Hei", "Droid Sans Fallback", "AR PL UMing CN"):
        if cand in have:
            matplotlib.rcParams["font.sans-serif"] = [cand]
            break
    matplotlib.rcParams["axes.unicode_minus"] = False

    fig, ax = plt.subplots(4, 1, figsize=(13, 12), sharex=True)

    spans = [
        ("空中（起飞 + 导航）", t_arm, t_fold, "#4C9BE8"),
        ("折展 + 带速下降", t_fold, t_ext2, "#F0A93B"),
        ("触地", t_ext2, t_touch, "#D9534F"),
        ("地面导航", t_touch, t_end, "#5CB85C"),
    ]
    for a in ax:
        for name, s, en, c in spans:
            if s is None or en is None or en <= s:
                continue
            a.axvspan(s, en, color=c, alpha=0.10, lw=0)
        for tv in (t_fold, t_ext2, t_touch, t_ground):
            if tv is not None:
                a.axvline(tv, color="0.55", ls=":", lw=1)
        a.grid(alpha=0.3)

    # ① 高度
    ax[0].plot(tr, alt, "k-", lw=1.8, label="真值高度（模型底面离地）")
    ax[0].axhline(0, color="0.3", lw=0.8)
    ax[0].set_ylabel("高度 (m)")
    ax[0].set_title("空地统一任务：高度 / 位移 / 速度 / 加速度（全部为 Gazebo 真值）",
                    fontsize=13)
    # 关键事件竖线标注
    for tv, lab in ((t_fold, "折展"), (t_ext2, "切 ext2"), (t_touch, "触地")):
        if tv is not None:
            ax[0].axvline(tv, color="0.45", ls=":", lw=1.2)
            ax[0].text(tv, ax[0].get_ylim()[1] * 0.96, lab, rotation=90,
                       va="top", ha="right", fontsize=8, color="0.35")

    # ② 位移
    ax[1].plot(tr, n, "C0-", lw=1.6, label="北 (m)")
    ax[1].plot(tr, e, "C3-", lw=1.6, label="东 (m)")
    ax[1].plot(tr, dist, "k--", lw=1.2, label="累计路程 (m)")
    ax[1].set_ylabel("位移 (m)")
    ax[1].legend(loc="upper left", ncol=3)

    # ③ 速度
    ax[2].plot(tr, vn, "C0-", lw=1.5, label="v_北")
    ax[2].plot(tr, ve, "C3-", lw=1.5, label="v_东")
    ax[2].plot(tr, vz, "C2-", lw=1.5, label="v_垂直（正=上升）")
    ax[2].plot(tr, vh, "k--", lw=1.1, label="水平速度")
    ax[2].axhline(0, color="0.3", lw=0.8)
    ax[2].set_ylabel("速度 (m/s)")
    ax[2].legend(loc="upper left", ncol=4, fontsize=9)

    # ④ 加速度
    ax[3].plot(tr, an, "C0-", lw=1.3, label="a_北")
    ax[3].plot(tr, ae, "C3-", lw=1.3, label="a_东")
    ax[3].plot(tr, az, "C2-", lw=1.3, label="a_垂直")
    ax[3].axhline(0, color="0.3", lw=0.8)
    ax[3].set_ylabel("加速度 (m/s²)")
    ax[3].set_xlabel("时间 (s，相对任务开始)")
    ax[3].legend(loc="upper left", ncol=3, fontsize=9)

    # 相位标签：用图例色块，不用文字叠在图上（触地段只有 0.4 s，文字必重叠）
    from matplotlib.patches import Patch
    handles, labels = [], []
    for name, s, en, c in spans:
        if s is None or en is None or en <= s:
            continue
        handles.append(Patch(facecolor=c, alpha=0.35))
        labels.append(f"{name}（{en - s:.1f}s）")
    h0, l0 = ax[0].get_legend_handles_labels()
    ax[0].legend(h0 + handles, l0 + labels, loc="upper right",
                 ncol=2, fontsize=8, framealpha=0.9)

    fig.tight_layout()
    fig.savefig(args.out, dpi=115)
    print(f"图已保存 {args.out}")

    # 摘要
    i_touch = int(np.searchsorted(tr, t_touch))
    i_end = len(tr) - 1
    print(f"\n真值摘要（录到 {len(tr)} 帧，{tr[0]:.1f}~{tr[-1]:.1f} s）")
    print(f"  最高点        {alt.max():.2f} m")
    print(f"  触地时位置    NED=({n[i_touch]:+.2f},{e[i_touch]:+.2f})")
    print(f"  结束时位置    NED=({n[i_end]:+.2f},{e[i_end]:+.2f})")
    print(f"  地面段行驶    {dist[i_end] - dist[i_touch]:.2f} m")
    print(f"  最大水平速度  {vh.max():.2f} m/s   最大垂直速度 {abs(vz).max():.2f} m/s")
    print(f"  最大加速度    |a|={np.max(np.hypot(an, ae)):.2f} m/s²  "
          f"垂直 {abs(az).max():.2f} m/s²")
    return 0


if __name__ == "__main__":
    sys.exit(main())
