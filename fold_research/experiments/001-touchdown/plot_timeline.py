#!/usr/bin/env python3
"""
plot_timeline.py —— 触地全过程时间轴：高度 / 速度 / 加速度 + 事件标注

三个面板
    ① 轮缘离地间隙（Gazebo 真值） + 摆臂角（右轴）
    ② 速度：vn 前向 / vd 垂直（Gazebo 真值，NED，vd>0 = 下降）
    ③ 竖直加速度：IMU 比力（ULog），虚线 = −9.81（1g）

标注
    发摆臂指令(0°) / 摆臂到位(34°) / 切档 187 / 模态切换(ext1)
    断桨(phase 0→1) / 接轮(phase 1→2)  —— 仅当模块真的切了相才画
    首次接触

时钟
    pose 轴：录制起点 = 0
    meta 的 t_fold/t_gear/t_switch 是脚本时钟，减 t_rec0 即为 pose 轴
    ULog：用**高度形状互相关**对齐（比用速度稳），pose_t = ulog_t − lag

用法
    python3 plot_timeline.py /tmp/td26 [--ulog xxx.ulg] [--px4-log xx.log] [-o out.png]
"""

import argparse
import json
import os
import re
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from touchdown_analyze import (parse_pose, quat_to_R, rot_x_deg,
                               WHEEL_LINKS, WHEEL_OFF, cyl_lowest)

plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "Noto Sans CJK SC",
                                   "WenQuanYi Zen Hei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


# ------------------------------------------------------------------ 时钟对齐
def align_ulog(ulog_path, tp, h_pose):
    """返回 (lag, 相关系数)；pose_t = ulog_t − lag"""
    from pyulog import ULog
    u = ULog(ulog_path)
    D = {d.name: d.data for d in u.data_list}
    if "sensor_combined" not in D or "vehicle_local_position" not in D:
        return None, None
    lpn = D["vehicle_local_position"]
    tk = lpn["timestamp"] / 1e6
    z = -lpn["z"]                        # NED z 向下 → 取反得高度
    best = (-9.0, None)
    for lag in np.arange(0.0, 150.0, 0.1):
        ta = tk - lag
        ov = (ta >= tp[0]) & (ta <= tp[-1])
        if ov.sum() < 200:
            continue
        if (ta[ov].max() - ta[ov].min()) < 15.0:
            continue
        b = np.interp(ta[ov], tp, h_pose)
        c = np.corrcoef(z[ov], b)[0, 1]
        if np.isfinite(c) and c > best[0]:
            best = (c, lag)
    return best[1], best[0]


def load_imu(ulog_path, lag):
    from pyulog import ULog
    u = ULog(ulog_path)
    D = {d.name: d.data for d in u.data_list}
    sc = D.get("sensor_combined")
    if sc is None:
        return None, None
    return sc["timestamp"] / 1e6 - lag, np.array(sc["accelerometer_m_s2[2]"])


def parse_phase_lines(path):
    """模块自己打印的 phase 切换（只有真的切了相才有）"""
    out = []
    for ln in open(path, errors="ignore"):
        m = re.search(r"phase\s+(-?\d+)\s*->\s*(-?\d+)\s+at t=([\d.]+)\s*s\s+above=([\d.]+)", ln)
        if m:
            out.append((int(m.group(1)), int(m.group(2)),
                        float(m.group(3)), float(m.group(4))))
    return out


# ------------------------------------------------------------------ 主流程
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dir")
    ap.add_argument("--ulog", default="")
    ap.add_argument("--px4-log", default="")
    ap.add_argument("-o", "--out", default="timeline.png")
    args = ap.parse_args()

    meta = {}
    mp = os.path.join(args.dir, "meta.json")
    if os.path.exists(mp):
        meta = json.load(open(mp))

    t_raw, d = parse_pose(os.path.join(args.dir, "pose.txt"))
    t = t_raw - t_raw[0]
    body_p, body_q = d["airground_0"]
    n = len(t)

    # ---- 最低轮缘离地间隙 + 摆臂角 ----
    rim = np.full((len(WHEEL_LINKS), n), np.nan)
    arm = np.full(n, np.nan)
    for i in range(n):
        Rb = quat_to_R(body_q[i])
        pb = body_p[i]
        if "link9" in d:
            arm[i] = rot_x_deg(d["link9"][1][i])
        for k, w in enumerate(WHEEL_LINKS):
            if w in d:
                pl, ql = d[w][0][i], d[w][1][i]
                Rl = quat_to_R(ql)
                c = pb + Rb @ (pl + Rl @ WHEEL_OFF)
                rim[k, i] = cyl_lowest(c, Rb @ Rl)
    rim_min = np.nanmin(rim, axis=0)

    # ---- 速度（Gazebo 真值，NED）----
    vN = np.gradient(body_p[:, 1], t)
    vE = np.gradient(body_p[:, 0], t)
    vD = -np.gradient(body_p[:, 2], t)
    vH = np.hypot(vN, vE)

    # ---- 事件（pose 轴）----
    off = meta.get("t_rec0", 0.0)
    ev = []          # (t, 标签, 颜色)
    t_fold = meta.get("t_fold")
    fold_deg = meta.get("fold_deg", 34.0)
    if t_fold is not None:
        ev.append((t_fold - off, "发摆臂指令 0°", "C3"))
        ok = np.abs(np.abs(arm) - fold_deg) < 1.0
        if ok.any():
            ev.append((t[ok][0], f"摆臂到位 {fold_deg:.0f}°", "C3"))
    if meta.get("t_gear") is not None:
        ev.append((meta["t_gear"] - off, "切档 187", "purple"))
    t_switch = None
    if meta.get("t_switch") is not None:
        t_switch = meta["t_switch"] - off
        ev.append((t_switch, "模态切换 → ext1", "C2"))
    if args.px4_log and os.path.exists(args.px4_log) and t_switch is not None:
        for a, b, tt, ab in parse_phase_lines(args.px4_log):
            tp = t_switch + tt
            if (a, b) == (0, 1):
                ev.append((tp, f"断桨（above={ab:.3f}）", "C1"))
            elif (a, b) == (1, 2):
                ev.append((tp, f"接轮（above={ab:.3f}）", "C4"))
    below = rim_min <= 0.002
    t_touch = t[np.argmax(below)] if below.any() else None
    if t_touch is not None:
        ev.append((t_touch, "首次接触", "r"))

    # 只保留落在本条录制时间窗内的事件；超出说明模块在这段时间里根本没切相
    ev = [(tt, lab, col) for tt, lab, col in ev if t[0] <= tt <= t[-1]]

    # ---- ULog ----
    t_acc = az = None
    if args.ulog and os.path.exists(args.ulog):
        lag, corr = align_ulog(args.ulog, t, body_p[:, 2])
        if lag is not None:
            print(f"ULog 对齐：pose_t = ulog_t − {lag:.1f} s（高度相关系数 {corr:.3f}）")
            t_acc, az = load_imu(args.ulog, lag)

    # ---- 绘图 ----
    fig, ax = plt.subplots(3, 1, figsize=(13, 10.5), sharex=True,
                           gridspec_kw={"height_ratios": [1.3, 1.0, 0.85]})
    ev = sorted(ev, key=lambda x: x[0])

    # ① 高度 + 摆臂角
    a0 = ax[0]
    a0.plot(t, rim_min * 1000, "C0", lw=1.8, label="最低轮缘离地间隙")
    a0.axhline(0, color="k", lw=0.8)
    a0.set_ylabel("离地间隙 / mm")
    a0.set_title("① 高度（Gazebo 真值）与摆臂角", loc="left")
    a0.grid(alpha=0.3)
    a0b = a0.twinx()
    a0b.plot(t, np.abs(arm), "C3", lw=1.6, alpha=0.85, label="摆臂角")
    a0b.set_ylabel("摆臂角 / °")
    a0b.set_ylim(-2, 42)
    l1, lb1 = a0.get_legend_handles_labels()
    l2, lb2 = a0b.get_legend_handles_labels()
    a0.legend(l1 + l2, lb1 + lb2, fontsize=9, loc="center right")

    if t_fold is not None:
        t0 = t_fold - off
        win = meta.get("fold_s", 0.70)
        a0.axvspan(t0, t0 + win, color="C3", alpha=0.12)
        h0 = float(np.interp(t0, t, rim_min))
        sel = (t >= t0) & (t <= t0 + 7.0)
        if sel.any():
            hmax = float(np.nanmax(rim_min[sel]))
            tk_ = t[sel][int(np.nanargmax(rim_min[sel]))]
            a0.annotate(f"折展起点 {h0 * 1000:.0f} mm",
                        xy=(t0, h0 * 1000), xytext=(t0 - 9.5, h0 * 1000 + 700),
                        fontsize=9, color="C3",
                        arrowprops=dict(arrowstyle="->", color="C3", lw=1.0))
            a0.annotate(f"反升到 {hmax * 1000:.0f} mm（{(hmax - h0) * 1000:+.0f} mm）",
                        xy=(tk_, hmax * 1000), xytext=(tk_ + 1.2, hmax * 1000 + 400),
                        fontsize=9, color="C3",
                        arrowprops=dict(arrowstyle="->", color="C3", lw=1.0))
            a0.plot([t0, tk_], [h0 * 1000, hmax * 1000], "o", color="C3", ms=4)

    # ② 速度
    ax[1].plot(t, vN, "C0", lw=1.5, label="vn 前向")
    ax[1].plot(t, vH, "C9", lw=1.0, ls=":", label="|v| 水平")
    ax[1].plot(t, vD, "C2", lw=1.5, label="vd 垂直（>0 下降）")
    ax[1].axhline(0, color="k", lw=0.8)
    ax[1].set_ylabel("速度 m/s")
    ax[1].set_title("② 速度（Gazebo 真值，NED）", loc="left")
    ax[1].legend(fontsize=9, ncol=3, loc="lower right")
    ax[1].grid(alpha=0.3)

    # ③ 加速度
    if az is not None:
        ax[2].plot(t_acc, np.clip(az, -40, 40), "C5", lw=0.7,
                   label="IMU 竖直比力（截到 ±40）")
        ax[2].axhline(-9.81, color="k", ls="--", lw=0.9, label="−9.81（1g）")
        big = np.abs(az) > 40
        if big.any():
            tb = t_acc[big][0]
            ax[2].axvline(tb, color="r", lw=0.8, alpha=0.6)
            ax[2].text(tb + 0.4, 30, f"触地冲击 {az.min():.0f} m/s²（图上截断）",
                       fontsize=8, color="r", va="top")
        ax[2].set_ylim(-22, 40)
        ax[2].set_ylabel("加速度 m/s²")
        ax[2].legend(fontsize=9, loc="lower left", ncol=2)
    else:
        ax[2].text(0.5, 0.5, "无 ULog 加速度", ha="center", va="center",
                   transform=ax[2].transAxes)
        ax[2].set_ylabel("加速度 m/s²")
    ax[2].set_title("③ 竖直加速度（PX4 IMU 比力）", loc="left")
    ax[2].set_xlabel("t / s（pose 录制起点 = 0）")
    ax[2].grid(alpha=0.3)
    ax[2].set_xlim(t[0] - 0.8, t[-1] + 1.2)      # 只看本条录制窗，不被 ULog 长尾拉扁

    # ---- 竖线 + 顶部标签（错开层级避免重叠）----
    used = []
    for tt, lab, col in ev:
        for a in ax:
            a.axvline(tt, color=col, ls="--", lw=1.1, alpha=0.8)
        lvl = 0
        while any(abs(tt - u0) < 2.4 and lv == lvl for u0, lv in used):
            lvl += 1
        used.append((tt, lvl))
        ax[0].annotate(lab, xy=(tt, 1.0), xycoords=("data", "axes fraction"),
                       xytext=(2, -2 - 26 * lvl), textcoords="offset points",
                       rotation=90, va="top", ha="left", fontsize=8.5, color=col)

    fig.suptitle("带速轻触地全过程 —— 高度 / 速度 / 加速度，标注舵机与模态切换时刻",
                 fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.965))
    fig.savefig(args.out, dpi=130)

    print("\n事件时刻（pose 轴）：")
    for tt, lab, col in ev:
        print(f"  {tt:7.3f} s   {lab}")
    if t_fold is not None:
        print(f"\n折展窗口 {t_fold - off:.3f} ~ {t_fold - off + meta.get('fold_s', 0.7):.3f} s")
    print(f"\n已保存 {args.out}")


if __name__ == "__main__":
    main()
