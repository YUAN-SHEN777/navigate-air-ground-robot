#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""plot_track6.py —— 六张图：位置/速度 × x/y/z，指令 vs 实测

数据：`results/latest/track_full_chain.csv`
      t, cmd_{n,e,d}, act_{n,e,d}, cv_{n,e,d}, av_{n,e,d}
      cmd_* = 轨迹指令（NED），act_* = PX4/EKF 实测（NED）
      cv_*  = 指令速度，av_* = EKF 实测速度

⚠️ 内部是 NED（PX4），绘图统一转成 **ENU**（与 Gazebo 世界、plan_*.yaml 一致）：
      x_enu = e,  y_enu = n,  z_enu = −d
"""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "Noto Sans CJK SC",
                                   "WenQuanYi Zen Hei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

HERE = os.path.dirname(os.path.abspath(__file__))
CSV = os.path.join(HERE, "results/latest/track_full_chain.csv")
OUT = os.path.join(HERE, "results/latest/track6.png")

d = np.genfromtxt(CSV, delimiter=",", names=True)
t = d["t"]

# NED → ENU
cmd_p = np.column_stack([d["cmd_e"], d["cmd_n"], -d["cmd_d"]])
act_p = np.column_stack([d["act_e"], d["act_n"], -d["act_d"]])
cmd_v = np.column_stack([d["cv_e"], d["cv_n"], -d["cv_d"]])
# ⚠️ CSV 里只有 av_n / av_e，没有 av_d（PX4 的 LOCAL_POSITION_NED 没带 vz 字段）。
#    为了让三轴可比，实测速度统一用**位置差分**（EKF 位置已验证与真值差 <0.12 m）。
act_v = np.gradient(act_p, t, axis=0)

AXES = [("x", "x（东）", 0), ("y", "y（北）", 1), ("z", "z（高）", 2)]

fig, axes = plt.subplots(2, 3, figsize=(16, 8.5), sharex=True)
fig.suptitle(f"纯飞行跟踪：指令 vs 实测（{t[-1]:.1f} s，{len(t)} 帧 @50 Hz）"
             f"   ——   plan_3d_v3, air_speed=1.5 / a=1.2",
             fontsize=13, fontweight="bold")

for i, (key, label, k) in enumerate(AXES):
    ax = axes[0, i]
    ax.plot(t, cmd_p[:, k], "-", lw=1.8, color="#1f77b4", label="指令（轨迹）")
    ax.plot(t, act_p[:, k], "-", lw=1.4, color="#d62728", alpha=0.85,
            label="实测（EKF）")
    err = act_p[:, k] - cmd_p[:, k]
    ax.fill_between(t, cmd_p[:, k], act_p[:, k], color="#d62728", alpha=0.12)
    rms = float(np.sqrt(np.mean(err ** 2)))
    mx = float(np.max(np.abs(err)))
    ax.set_title(f"位置 {label}    RMS {rms:.3f} m / 峰值 {mx:.3f} m",
                 fontsize=11)
    ax.set_ylabel("位置 [m]")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=9, loc="best")

    ax = axes[1, i]
    ax.plot(t, cmd_v[:, k], "-", lw=1.8, color="#1f77b4", label="指令（轨迹）")
    ax.plot(t, act_v[:, k], "-", lw=1.4, color="#d62728", alpha=0.85,
            label="实测（EKF）")
    verr = act_v[:, k] - cmd_v[:, k]
    vrms = float(np.sqrt(np.mean(verr ** 2)))
    ax.set_title(f"速度 {label}    RMS {vrms:.3f} m/s", fontsize=11)
    ax.set_ylabel("速度 [m/s]")
    ax.set_xlabel("t [s]")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=9, loc="best")

fig.tight_layout(rect=(0, 0, 1, 0.96))
fig.savefig(OUT, dpi=130)
print(f"→ {OUT}")

# 文字摘要
print("\n各轴误差摘要：")
for key, label, k in AXES:
    e = act_p[:, k] - cmd_p[:, k]
    ev = act_v[:, k] - cmd_v[:, k]
    print(f"  {label}:  位置 RMS {np.sqrt(np.mean(e**2)):.3f} m / "
          f"峰值 {np.max(np.abs(e)):.3f} m   |   "
          f"速度 RMS {np.sqrt(np.mean(ev**2)):.3f} m/s")
