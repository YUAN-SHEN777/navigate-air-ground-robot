#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
plot_traj.py —— 把采集到的 SRP 轨迹画出来（库，由 run.py 调用）

产出两张图：
  srp_traj.png      左：XY 俯视图（含障碍与测试点）；右：地面轨迹的高度/速度/加速度
  srp_traj_air.png  空中轨迹的高度/速度/加速度三段

场景几何（障碍、测试点）来自 config.json 的 `scene`，不在代码里硬编码。
"""
from __future__ import annotations

import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from trajectory import Trajectory  # noqa: E402

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import patches as mpatches  # noqa: E402


def _setup_font(cfg):
    fonts = cfg.get("plot", {}).get("cjk_fonts") or ["DejaVu Sans"]
    plt.rcParams["font.sans-serif"] = fonts
    plt.rcParams["axes.unicode_minus"] = False


def _series(ax, s, key, ylabel, title, color):
    t = s["t"]
    if key == "z":
        y = s["p_enu"][:, 2]
    elif key == "v":
        y = np.linalg.norm(s["v_enu"], axis=1)
    elif key == "a":
        y = np.linalg.norm(s["acc_enu"], axis=1)
    else:
        raise ValueError(key)
    ax.plot(t, y, color=color, lw=1.6)
    ax.set_ylabel(ylabel)
    ax.set_title(title, fontsize=10)
    ax.grid(alpha=0.3)
    return y


def _draw_obstacles(ax, scene):
    """画场地边界与障碍。障碍名称进图例，不直接标在矩形上——
    因为中央长墙很窄（0.4 m）且纵跨全场，文字不管放哪都会压到边框或轨迹。"""
    handles = []
    b = scene.get("bounds") or {}
    if b:
        ax.add_patch(mpatches.Rectangle(
            (b["x0"], b["y0"]), b["x1"] - b["x0"], b["y1"] - b["y0"],
            fill=False, ec="#888", lw=2.0, ls="--"))
    for ob in scene.get("obstacles") or []:
        ax.add_patch(mpatches.Rectangle(
            (ob["x0"], ob["y0"]), ob["x1"] - ob["x0"], ob["y1"] - ob["y0"],
            fc="#bbbbbb", ec="#666", lw=1.0, alpha=0.75, zorder=1))
        handles.append(mpatches.Patch(
            fc="#bbbbbb", ec="#666", alpha=0.75,
            label=f"{ob['name']} z={ob['z0']:g}~{ob['z1']:g}"))
    return handles


def make_plots(ground_path: str, air_path: str, out_path: str, cfg: dict) -> dict:
    _setup_font(cfg)
    scene = cfg.get("scene") or {}
    dpi = int(cfg.get("plot", {}).get("dpi", 130))

    g_t = Trajectory.from_yaml(ground_path)
    a_t = Trajectory.from_yaml(air_path)
    g = g_t.sample(0.01)
    a = a_t.sample(0.01)

    # ================================================== 图 1：XY + 地面时间历程
    fig = plt.figure(figsize=(16, 9))
    # 左栏放 XY（受 equal 纵横比约束），右栏放时间历程，避免 XY 被拉扁留大片空白
    gs = fig.add_gridspec(3, 2, width_ratios=[1.05, 1.0], hspace=0.42, wspace=0.18)
    ax = fig.add_subplot(gs[:, 0])

    ob_handles = _draw_obstacles(ax, scene)

    gp, ap_ = g["p_enu"], a["p_enu"]
    ax.plot(gp[:, 0], gp[:, 1], color="#1f77b4", lw=2.4, alpha=0.9, zorder=3,
            label=f"地面轨迹 {g_t.total_duration:.2f}s / {len(g_t.pieces)}段")
    ax.plot(ap_[:, 0], ap_[:, 1], color="#d62728", lw=1.2, alpha=0.45, zorder=2)
    sc = ax.scatter(ap_[:, 0], ap_[:, 1], c=ap_[:, 2], cmap="autumn", s=16,
                    vmin=0, vmax=max(1.6, float(ap_[:, 2].max())), zorder=4,
                    label=f"空中轨迹 {a_t.total_duration:.2f}s / {len(a_t.pieces)}段")

    for name, (x, y, z) in (scene.get("test_goals") or {}).items():
        col = "#2ca02c" if z == 0 else "#6a3d9a"
        ax.plot(x, y, "o", ms=9, mfc="white", mec=col, mew=2.0, zorder=6)
        ax.annotate(f"{name} z={z:g}", (x, y), textcoords="offset points",
                    xytext=(8, 5), fontsize=9, color=col, zorder=7)

    ax.plot(*gp[0, :2], "s", ms=10, color="#0d4a75", zorder=7)
    ax.annotate("地面起点", gp[0, :2], textcoords="offset points",
                xytext=(6, -16), fontsize=9, color="#0d4a75")
    ax.plot(*ap_[0, :2], "^", ms=11, color="#8b0000", zorder=7)
    ax.annotate("空中段起点", ap_[0, :2], textcoords="offset points",
                xytext=(-76, -24), fontsize=9, color="#8b0000")

    ax.set_xlabel("东 x (m)")
    ax.set_ylabel("北 y (m)")
    ax.set_title("SRP 轨迹 XY 俯视图（空中点颜色 = 高度）")
    ax.grid(alpha=0.3)
    ax.set_aspect("equal", adjustable="box")
    b = scene.get("bounds") or {"x0": -3.3, "x1": 7.3, "y0": -4.8, "y1": 4.8}
    ax.set_xlim(b["x0"] - 0.3, b["x1"] + 0.3)
    ax.set_ylim(b["y0"] - 0.3, b["y1"] + 0.3)
    # 横向色标贴底，竖着放会和右栏纵轴标签挤在一起
    cb = fig.colorbar(sc, ax=ax, orientation="horizontal",
                      pad=0.06, fraction=0.045, aspect=38)
    cb.set_label("空中高度 z (m)", fontsize=9)
    cb.ax.tick_params(labelsize=8)
    ax.legend(handles=ob_handles + ax.get_legend_handles_labels()[0],
              loc="lower right", fontsize=8.5, framealpha=0.92)

    _series(fig.add_subplot(gs[0, 1]), g, "z", "高度 z (m)", "高度（地面轨迹）", "#1f77b4")
    _series(fig.add_subplot(gs[1, 1]), g, "v", "速度 |v| (m/s)", "速度（地面轨迹）", "#1f77b4")
    ax4 = fig.add_subplot(gs[2, 1])
    _series(ax4, g, "a", "加速度 |a| (m/s²)", "加速度（地面轨迹）", "#1f77b4")
    ax4.set_xlabel("时间 t (s)")

    fig.suptitle("SRP 发布的真实轨迹：地面 2D / 空中 3D", fontsize=14, y=0.98)
    fig.savefig(out_path, dpi=dpi, bbox_inches="tight")
    plt.close(fig)

    # ================================================== 图 2：空中时间历程
    out2 = out_path.replace(".png", "_air.png")
    fig2, axes = plt.subplots(3, 1, figsize=(13, 8.5), sharex=True)
    z = _series(axes[0], a, "z", "高度 z (m)", "高度（空中轨迹）", "#d62728")
    _series(axes[1], a, "v", "速度 |v| (m/s)", "速度（空中轨迹）", "#d62728")
    axa = axes[2]
    _series(axa, a, "a", "加速度 |a| (m/s²)", "加速度（空中轨迹）", "#d62728")
    axa.set_xlabel("时间 t (s)")

    # 标出障碍顶面，直观看出"从墙顶飞过"
    for ob in scene.get("obstacles") or []:
        axes[0].axhline(ob["z1"], color="#666", lw=0.8, ls="--")
        axes[0].annotate(f"{ob['name']}顶 {ob['z1']:g} m",
                         (a["t"][0], ob["z1"]), textcoords="offset points",
                         xytext=(4, 4), fontsize=8, color="#666")
    fig2.suptitle("SRP 空中 3D 轨迹时间历程", fontsize=13)
    fig2.tight_layout()
    fig2.savefig(out2, dpi=dpi, bbox_inches="tight")
    plt.close(fig2)

    info = {
        "png": out_path,
        "png_air": out2,
        "ground": {
            "plan_id": g_t.plan_id, "n_pieces": len(g_t.pieces),
            "duration_s": round(g_t.total_duration, 4),
            "max_speed_mps": round(float(np.linalg.norm(g["v_enu"], axis=1).max()), 4),
            "max_acc_mps2": round(float(np.linalg.norm(g["acc_enu"], axis=1).max()), 4),
            "start_enu": [round(float(x), 4) for x in gp[0]],
            "end_enu": [round(float(x), 4) for x in gp[-1]],
        },
        "air": {
            "plan_id": a_t.plan_id, "n_pieces": len(a_t.pieces),
            "duration_s": round(a_t.total_duration, 4),
            "max_speed_mps": round(float(np.linalg.norm(a["v_enu"], axis=1).max()), 4),
            "max_acc_mps2": round(float(np.linalg.norm(a["acc_enu"], axis=1).max()), 4),
            "max_height_m": round(float(z.max()), 4),
            "start_enu": [round(float(x), 4) for x in ap_[0]],
            "end_enu": [round(float(x), 4) for x in ap_[-1]],
        },
    }
    print(f"已写出 {out_path}")
    print(f"已写出 {out2}")
    for k in ("ground", "air"):
        d = info[k]
        print(f"  {k:6s} plan_id={d['plan_id']} {d['n_pieces']}段 "
              f"{d['duration_s']:.3f}s  峰值速度 {d['max_speed_mps']:.3f} m/s  "
              f"峰值加速度 {d['max_acc_mps2']:.3f} m/s²")
    return info


def main():
    """独立运行（调试用）：读 config.json 找 results/latest"""
    import argparse
    import json

    ap = argparse.ArgumentParser(description="SRP 轨迹出图（调试入口）")
    ap.add_argument("--ground", default=None)
    ap.add_argument("--air", default=None)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    with open(os.path.join(HERE, "config.json"), encoding="utf-8") as f:
        cfg = json.load(f)

    run_dir = os.path.realpath(os.path.join(HERE, "results", "latest"))
    gp = args.ground or os.path.join(run_dir, "capture", "plan_ground.yaml")
    apath = args.air or os.path.join(run_dir, "capture", "plan_air.yaml")
    out = args.out or os.path.join(run_dir, "srp_traj.png")
    for p in (gp, apath):
        if not os.path.exists(p):
            sys.exit(f"找不到 {p}")
    make_plots(gp, apath, out, cfg)


if __name__ == "__main__":
    main()
