#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""plot_all.py —— 把三段 MINCO 轨迹画在一张图上，看「路径到底长什么样」

为什么单独写：`plot_traj.py` 是给单段用的（左 XY + 右剖面），
看不出三段之间的**衔接关系**，也看不到"为什么看着别扭"。

产出 `paths.png`，四个面板：
  (a) 俯视 x-y（ENU，米）：三段不同颜色，带方向箭头
  (b) 高度 vs 弧长：看爬升/下降剖面
  (c) 速度 vs 弧长 + 所需偏航率 ω = |v×a|/|v|²
  (d) 曲率半径 R = |v|/ω：直观看出拐角有多急

用法
----
  python3 plot_all.py --run results/2026-12-05_012912
  python3 plot_all.py --run results/2026-12-05_012912 -o /tmp/x.png
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from trajectory import Trajectory        # noqa: E402

import matplotlib                        # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt          # noqa: E402

plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "Noto Sans CJK SC",
                                   "WenQuanYi Zen Hei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

SEGS = [
    ("plan_ground.yaml", "① 地面（2D MINCO）", "#1f77b4"),
    ("plan_air.yaml",    "② 空中（3D MINCO）", "#2ca02c"),
    ("plan_land.yaml",   "④ 带速降落（3D MINCO）", "#d62728"),
]

# 世界文件的可能位置（宿主机 bind mount / 容器内）
WORLD_CANDIDATES = [
    os.path.expanduser("~/srp_work/srp/air_ground_robot_simulation/"
                       "bringup/worlds/hybrid_navigation_test.sdf"),
    "/work/srp/air_ground_robot_simulation/bringup/worlds/"
    "hybrid_navigation_test.sdf",
]

# SDF 里的英文名 → 图上的中文名（仅显示用）
NAME_ZH = {
    "ground_detour_block": "地面绕行方块",
    "ground_slalom_block": "地面绕柱方块",
    "flight_barrier": "中央长墙",
    "air_beam": "悬空梁",
}


def load_world_obstacles(skip_prefix=("boundary_",)):
    """**直接从仿真世界 SDF 读障碍**，不再手抄一份到 config。

    为什么改：`config.scene.obstacles` 原来是手工维护的副本，2026-12-05
    就因为只抄了 2 条、漏了 `ground_detour_block`，把“绕障碍的 L 形路径”
    误读成“规划在瞎走”。单一份真相才不会漂。

    返回 (obstacles, 来源路径)；找不到世界文件时返回 ([], None)。
    """
    for path in WORLD_CANDIDATES:
        if not os.path.exists(path):
            continue
        txt = open(path, encoding="utf-8").read()
        out = []
        for m in re.finditer(r'<model name="([^"]+)">(.*?)</model>', txt, re.S):
            name, body = m.group(1), m.group(2)
            if name == "ground_plane" or any(name.startswith(p) for p in skip_prefix):
                continue
            pm = re.search(r"<pose[^>]*>([^<]+)</pose>", body)
            sm = re.search(r"<box>\s*<size>([^<]+)</size>", body)
            if not (pm and sm):        # 无 box 的（如 *_pad 地标）跳过
                continue
            p = [float(v) for v in pm.group(1).split()[:3]]
            s = [float(v) for v in sm.group(1).split()[:3]]
            out.append(dict(
                name=NAME_ZH.get(name, name), sdf_name=name,
                x0=p[0] - s[0] / 2, x1=p[0] + s[0] / 2,
                y0=p[1] - s[1] / 2, y1=p[1] + s[1] / 2,
                z0=p[2] - s[2] / 2, z1=p[2] + s[2] / 2))
        return out, path
    return [], None


def load(path: str):
    t = Trajectory.from_yaml(path)
    T = float(t.total_duration)
    ts = np.arange(0.0, T + 1e-9, 0.02)
    pos = np.array([np.asarray(t.position(s), float) for s in ts])
    vel = np.array([np.asarray(t.velocity(s), float) for s in ts])
    acc = np.array([np.asarray(t.acceleration(s), float) for s in ts])
    sp = np.linalg.norm(vel, axis=1)
    s2 = vel[:, 0] ** 2 + vel[:, 1] ** 2
    om = np.zeros(len(ts))
    m = s2 > 1e-6
    # 世界系（ENU）下的曲率偏航率，取绝对值
    om[m] = np.abs(vel[m, 0] * acc[m, 1] - vel[m, 1] * acc[m, 0]) / s2[m]
    ds = np.linalg.norm(np.diff(pos[:, :2], axis=0), axis=1)
    arc = np.concatenate([[0.0], np.cumsum(ds)])
    return dict(ts=ts, pos=pos, vel=vel, acc=acc, sp=sp, om=om, arc=arc, T=T)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", default=None)
    ap.add_argument("-o", "--out", default=None)
    args = ap.parse_args()

    base = os.path.join(HERE, "results")
    run = args.run or os.path.join("results", sorted(
        d for d in os.listdir(base)
        if os.path.exists(os.path.join(base, d, "capture", "plan_land.yaml")))[-1])
    cap = os.path.join(HERE, run, "capture")
    out = args.out or os.path.join(HERE, run, "paths.png")

    data = []
    for fn, label, color in SEGS:
        p = os.path.join(cap, fn)
        if os.path.exists(p):
            data.append((label, color, load(p)))
        else:
            print(f"跳过（不存在）：{fn}")

    fig = plt.figure(figsize=(15, 11))
    ax1 = fig.add_subplot(2, 2, 1)
    ax2 = fig.add_subplot(2, 2, 2)
    ax3 = fig.add_subplot(2, 2, 3)
    ax4 = fig.add_subplot(2, 2, 4)

    # ---------- (a) 俯视 ----------
    # ⚠️ 障碍必须**从世界 SDF 读**，不能手抄：
    #    2026-12-05 就因为 config 里那份副本只列了 2 条（漏了 ground_detour_block），
    #    把“绕障碍的 L 形路径”误读成“规划在瞎走”。现在 SDF 是唯一真相，
    #    config.scene.obstacles 只在读不到世界文件时兑底，且会交叉校验。
    obs, world_src = load_world_obstacles()
    try:
        cfg = json.load(open(os.path.join(HERE, "config.json"), encoding="utf-8"))
    except Exception:                                  # noqa: BLE001
        cfg = {}
    scene = cfg.get("scene") or {}
    if obs:
        print(f"障碍来源：{world_src}（{len(obs)} 条）")
        cfg_obs = scene.get("obstacles") or []
        if cfg_obs and len(cfg_obs) != len(obs):
            print(f"  ⚠️ config.scene.obstacles 有 {len(cfg_obs)} 条，"
                  f"与世界里的 {len(obs)} 条不一致 —— 以世界为准")
    else:
        obs = scene.get("obstacles") or []
        print(f"⚠️ 读不到世界 SDF，兑底用 config.scene.obstacles（{len(obs)} 条）")

    for ob in obs:
        x0, x1 = float(ob["x0"]), float(ob["x1"])
        y0, y1 = float(ob["y0"]), float(ob["y1"])
        z0, z1 = float(ob.get("z0", 0.0)), float(ob.get("z1", 0.0))
        if z0 < 0.15:      # 落地障碍 → 实心
            ax1.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0,
                                        facecolor="0.45", edgecolor="k",
                                        alpha=0.55, zorder=0))
            ax1.text((x0 + x1) / 2, y0 - 0.28, f"{ob['name']}\n{z1:.1f} m 高",
                     ha="center", fontsize=7, zorder=1)
        else:              # 悬空 → 虚线框（不挡地面但挡飞行）
            ax1.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False,
                                        ls="--", ec="k", lw=1.2, zorder=0))
            ax1.text((x0 + x1) / 2, y1 + 0.3,
                     f"{ob['name']}（{z0:.1f}~{z1:.1f} m）",
                     ha="center", fontsize=7)
    b = scene.get("bounds") or {}
    if b:
        ax1.add_patch(plt.Rectangle((b["x0"], b["y0"]),
                                    b["x1"] - b["x0"], b["y1"] - b["y0"],
                                    fill=False, ec="0.6", lw=1, ls=":"))
    for gname, g in (scene.get("test_goals") or {}).items():
        ax1.plot(g[0], g[1], marker="*", color="#ff7f0e", ms=13,
                 mec="k", mew=0.5, zorder=3)
        ax1.annotate(gname, (g[0], g[1]), textcoords="offset points",
                     xytext=(7, -4), fontsize=8, color="#a5500a")

    for label, color, d in data:
        x, y = d["pos"][:, 0], d["pos"][:, 1]
        ax1.plot(x, y, color=color, lw=2.2, label=f"{label}  {d['T']:.2f}s")
        # 方向箭头（每 1/5 段一个）
        n = len(x)
        for k in range(0, n - 1, max(1, n // 5)):
            ax1.annotate("", xy=(x[k + 1], y[k + 1]), xytext=(x[k], y[k]),
                         arrowprops=dict(arrowstyle="-|>", color=color, lw=1.2))
        ax1.plot(x[0], y[0], "o", color=color, ms=8, mfc="white", mew=2)
        ax1.plot(x[-1], y[-1], "s", color=color, ms=8, mfc=color)
        # 首尾标注
        ax1.annotate(f"起点 {d['T']:.0f}s", (x[0], y[0]),
                     textcoords="offset points", xytext=(6, 8), fontsize=8,
                     color=color)
        ax1.annotate(f"终点 v={np.linalg.norm(d['vel'][-1]):.2f} m/s",
                     (x[-1], y[-1]), textcoords="offset points", xytext=(-70, -16),
                     fontsize=8, color=color)
    ax1.set_aspect("equal", adjustable="datalim")
    ax1.grid(alpha=0.3)
    ax1.set_xlabel("x 东 [m]")
    ax1.set_ylabel("y 北 [m]")
    ax1.set_title("(a) 俯视：三段 MINCO 轨迹 + 场景障碍\n"
                  "灰块=落地障碍（墙）  虚线框=悬空梁  ★=任务目标点")
    ax1.legend(fontsize=7, loc="lower left")

    # ---------- (b) 高度 vs 弧长 ----------
    for label, color, d in data:
        ax2.plot(d["arc"], d["pos"][:, 2], color=color, lw=2, label=label)
    ax2.grid(alpha=0.3)
    ax2.set_xlabel("沿航迹弧长 [m]")
    ax2.set_ylabel("高度 z [m]（ENU）")
    ax2.set_title("(b) 高度剖面：地面段恒定 0.095 m，空中段爬升，降落段下降")

    # ---------- (c) 速度与所需偏航率 ----------
    ax3b = ax3.twinx()
    for label, color, d in data:
        ax3.plot(d["arc"], d["sp"], color=color, lw=2, label=f"{label} 速度")
        ax3b.plot(d["arc"], np.degrees(d["om"]), color=color, lw=1.2, ls="--")
    ax3.set_xlabel("沿航迹弧长 [m]")
    ax3.set_ylabel("速度 |v| [m/s]")
    ax3b.set_ylabel("所需偏航率 ω [°/s]（虚线）")
    ax3b.axhline(30.2, color="k", ls=":", lw=1.5)
    ax3b.text(0.02, 31.5, "底盘实测 pivot 上限 30.2 °/s", fontsize=8)
    ax3.grid(alpha=0.3)
    ax3.set_title("(c) 速度剖面 + 曲率偏航率（虚线）")
    ax3.legend(fontsize=8, loc="upper left")

    # ---------- (d) 曲率半径 ----------
    for label, color, d in data:
        R = np.where(d["om"] > 1e-3, d["sp"] / np.maximum(d["om"], 1e-9), np.nan)
        ax4.plot(d["arc"], R, color=color, lw=1.8, label=label)
    ax4.set_yscale("log")
    ax4.grid(alpha=0.3, which="both")
    ax4.set_xlabel("沿航迹弧长 [m]")
    ax4.set_ylabel("转弯半径 R = |v|/ω [m]（对数）")
    ax4.axhline(0.28, color="k", ls=":", lw=1.5)
    ax4.text(0.02, 0.30, "摩擦圆实测最小转弯半径 0.28 m（roll=0.6）", fontsize=8)
    ax4.set_title("(d) 等效转弯半径：低于 0.28 m 只能靠原地 pivot")
    ax4.legend(fontsize=8)

    fig.suptitle(f"SRP MINCO 三段轨迹   {os.path.basename(run.rstrip('/'))}",
                 fontsize=13)
    fig.tight_layout(rect=[0, 0, 1, 0.97])
    os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
    fig.savefig(out, dpi=130)
    print(f"已写出 {out}")

    # 顺便打印关键数字
    for label, color, d in data:
        i = int(np.argmax(d["om"]))
        R = d["sp"][i] / max(d["om"][i], 1e-9)
        print(f"{label}: T={d['T']:.2f}s 弧长={d['arc'][-1]:.2f}m "
              f"v_max={d['sp'].max():.2f} maxω={np.degrees(d['om'].max()):.1f}°/s "
              f"R_min={R:.2f}m")
    return 0


if __name__ == "__main__":
    sys.exit(main())
