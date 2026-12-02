#!/usr/bin/env python3
"""
analyze_sweep.py —— 从 fold_sweep.py 录的 pose.txt 里自识别折展事件并出表

为什么单独写
------------
主脚本的时间轴容易和 Gazebo 的 sim 时间错位（实测基线 vn 读成 0）。
这里**从数据本身识别事件**：摆臂角（link9/link10 世界姿态反推）每到一个
新的平台就算一段，完全不依赖脚本时钟。

用法
----
    python3 analyze_sweep.py /tmp/fold_sweep/pose.txt [-o sweep.png]
"""

import argparse
import math
import re

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "Noto Sans CJK SC",
                                   "WenQuanYi Zen Hei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


def q2R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def euler_deg(q):
    R = q2R(q)
    return (math.degrees(math.atan2(R[2, 1], R[2, 2])),
            math.degrees(-math.asin(max(-1.0, min(1.0, R[2, 0])))))


def arm_deg(q):
    R = q2R(q)
    return math.degrees(math.atan2(R[2, 1], R[1, 1]))


def load(path):
    txt = open(path, errors="ignore").read()
    chunks = re.split(r"\nheader \{", "\n" + txt)[1:]
    T, P, Q, A = [], [], [], []
    for ch in chunks:
        m = re.search(r"stamp\s*\{\s*sec:\s*(-?\d+)\s*nsec:\s*(-?\d+)", ch)
        if not m:
            continue
        blk = dict()
        for pm in re.finditer(r"\npose \{(.*?)\n\}", ch, re.S):
            b = pm.group(1)
            nm = re.search(r'name:\s*"([^"]+)"', b)
            if not nm or nm.group(1).endswith("_visual"):
                continue

            def g(sec, key, dflt):
                s = re.search(sec + r"\s*\{(.*?)\}", b, re.S)
                if not s:
                    return dflt
                mm = re.search(key + r":\s*(-?[\d.eE+\-]+)", s.group(1))
                return float(mm.group(1)) if mm else dflt

            blk[nm.group(1)] = (
                np.array([g("position", "x", 0.0), g("position", "y", 0.0),
                          g("position", "z", 0.0)]),
                np.array([g("orientation", "x", 0.0), g("orientation", "y", 0.0),
                          g("orientation", "z", 0.0), g("orientation", "w", 1.0)]))
        if "airground_0" not in blk:
            continue
        T.append(int(m.group(1)) + int(m.group(2)) * 1e-9)
        P.append(blk["airground_0"][0])
        Q.append(blk["airground_0"][1])
        A.append(arm_deg(blk["link9"][1]) if "link9" in blk else np.nan)
    t = np.array(T)
    return t - t[0], np.array(P), np.array(Q), np.array(A)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("pose")
    ap.add_argument("-o", "--out", default="sweep.png")
    ap.add_argument("--post", type=float, default=3.0, help="折展后观察窗 (s)")
    ap.add_argument("--pre", type=float, default=1.5, help="折展前基线窗 (s)")
    args = ap.parse_args()

    t, pos, quat, arm = load(args.pose)
    print(f"pose {len(t)} 帧  时长 {t[-1]:.1f} s")

    dt = np.gradient(t)
    vN = np.gradient(pos[:, 1], t)        # ENU y = NED north
    vE = np.gradient(pos[:, 0], t)
    vU = np.gradient(pos[:, 2], t)
    rp = np.array([euler_deg(q) for q in quat])
    roll, pitch = rp[:, 0], rp[:, 1]

    # ---- 自动识别：找【平台】而不是找斜率 ----
    # 折展是一段斜坡，斜坡上的点不能当事件；只有“角速度≈0 且保持 ≥0.8 s”
    # 的段才是真的折到位。
    aa = np.abs(arm)
    n = len(t)
    plateaus = []          # (t_start, t_end, angle)
    i = 0
    while i < n:
        j = i
        while j + 1 < n and abs(aa[j + 1] - aa[i]) < 1.5:
            j += 1
        if (t[j] - t[i]) >= 0.8:
            plateaus.append((t[i], t[j], float(np.median(aa[i:j + 1]))))
        i = j + 1
    print(f"识别到 {len(plateaus)} 个角度平台："
          f"{[round(p[2]) for p in plateaus]}")

    # 每个“到位平台”（角度 >3）的事件 = 它前面的那段过渡
    events = []
    for k, (s, e, ang) in enumerate(plateaus):
        if ang <= 3.0:
            continue
        prev_end = plateaus[k - 1][1] if k > 0 else s - 1.0
        events.append((prev_end, s, ang))     # (过渡开始, 到位时刻, 角度)

    print("\n" + "=" * 98)
    print(f"{'折角':>6}{'vn基线':>9}{'Δvn跌幅':>9}{'ΔvU峰':>8}"
          f"{'roll峰峰':>10}{'pitch峰峰':>10}{'高度变化':>10}{'恢复vn':>9}{'恢复耗时':>9}")
    print("-" * 98)
    for (t_lo, t_hi, ang) in events:
        pre = (t >= t_lo - args.pre) & (t < t_lo)
        post = (t >= t_hi) & (t <= t_hi + args.post)
        if pre.sum() < 5 or post.sum() < 10:
            continue
        vn_b = float(np.median(vN[pre]))
        vu_b = float(np.median(vU[pre]))
        if abs(vn_b) < 0.15:
            print(f"{ang:6.0f}   跳过（此刻不在前飞，vn基线={vn_b:+.2f}）")
            continue
        dvn = vn_b - float(np.min(vN[post]))
        dvu = float(np.max(np.abs(vU[post] - vu_b)))
        roll_pp = float(np.ptp(roll[post]))
        pitch_pp = float(np.ptp(pitch[post]))
        dh = float(np.ptp(pos[post, 2]))
        vn_end = float(np.median(vN[(t >= t_hi + args.post - 0.8) & (t <= t_hi + args.post)]))
        rec = float("nan")
        idxs = np.where(post)[0]
        for kk in idxs:
            if (t[kk] - t_hi) < 0.4:
                continue
            tail = post & (t >= t[kk])
            if tail.sum() > 3 and np.all(np.abs(vN[tail] - vn_b) < 0.08):
                rec = t[kk] - t_hi
                break
        print(f"{ang:6.0f}{vn_b:9.2f}{dvn:9.2f}{dvu:8.2f}"
              f"{roll_pp:10.2f}{pitch_pp:10.2f}{dh:10.2f}{vn_end:9.2f}"
              f"{('%.2f' % rec) if rec == rec else '  >%.1f' % args.post:>9}")

    print("-" * 98)
    print("判读：Δvn跌幅 ≈ vn基线 意味着速度完全丢失；ΔvU峰 是垂直冲量；")
    print("      roll/pitch峰峰 是姿态被扰动的幅度；恢复vn 应回到 vn基线")

    plats = [(t_hi, ang) for (_, t_hi, ang) in events]

    # ---- 绘图 ----
    fig, ax = plt.subplots(4, 1, figsize=(13, 11), sharex=True)
    ax[0].plot(t, arm, lw=1.4)
    ax[0].set_ylabel("摆臂角 / °")
    ax[0].grid(alpha=0.3)
    for te, ang in plats:
        ax[0].axvline(te, color="C3", ls=":", lw=1)

    ax[1].plot(t, vN, "C0", lw=1.2, label="vn（前向，真值）")
    ax[1].plot(t, vU, "C2", lw=0.9, label="vU（垂直，真值）")
    ax[1].axhline(0, color="k", lw=0.6)
    ax[1].set_ylabel("速度 m/s")
    ax[1].legend(fontsize=8)
    ax[1].grid(alpha=0.3)

    ax[2].plot(t, roll, "C1", lw=1.0, label="roll")
    ax[2].plot(t, pitch, "C4", lw=1.0, label="pitch")
    ax[2].set_ylabel("姿态 / °")
    ax[2].legend(fontsize=8)
    ax[2].grid(alpha=0.3)

    ax[3].plot(t, pos[:, 2], "C5", lw=1.2)
    ax[3].set_ylabel("高度 m")
    ax[3].set_xlabel("t / s（录制起点 = 0）")
    ax[3].grid(alpha=0.3)

    for a in ax:
        for te, ang in plats:
            a.axvline(te, color="C3", ls=":", lw=0.8)

    fig.suptitle("折展角 × 可控性扫描（Gazebo 真值）", fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(args.out, dpi=130)
    print(f"\n已保存 {args.out}")


if __name__ == "__main__":
    main()
