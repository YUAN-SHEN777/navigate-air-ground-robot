#!/usr/bin/env python3
"""
plot_fold_chain.py —— 把"折展反升"的完整因果链画在一张图上

五个面板，横轴统一为「相对折展指令时刻的秒数」，0 = 脚本发出折展指令

    ① 加速度计 az（比力）      1g 基线 −9.81，0 线 = 失重
    ② 速度误差累积              ∫(az+9.81)dt  与  EKF_vz − 真值_vz
    ③ 竖直速度三路            指令 vz / EKF vz / 真值 vz
    ④ 油门与推力               actuator_motors.control[0]，推力 ∝ 油门²
    ⑤ 高度                    真值

用法
    python3 plot_fold_chain.py <xxx.ulg> [-o out.png]
"""

import argparse
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from pyulog import ULog

plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "Noto Sans CJK SC",
                                   "WenQuanYi Zen Hei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


def load(path):
    u = ULog(path)
    return {d.name: d.data for d in u.data_list}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ulog")
    ap.add_argument("-o", "--out", default="fold_chain.png")
    ap.add_argument("--t0", type=float, default=None,
                    help="折展指令时刻（ulog 秒）。缺省自动从 setpoint 跳变里找")
    args = ap.parse_args()

    D = load(args.ulog)
    sc = D["sensor_combined"]
    ta = sc["timestamp"] / 1e6
    az = np.array(sc["accelerometer_m_s2[2]"])
    ez = np.array(sc["accelerometer_m_s2[2]"])
    ax_ = np.array(sc["accelerometer_m_s2[0]"])
    ay_ = np.array(sc["accelerometer_m_s2[1]"])

    lpn = D["vehicle_local_position"]
    te = lpn["timestamp"] / 1e6
    ekf_vz = np.array(lpn["vz"])

    sp = D["vehicle_local_position_setpoint"]
    tsv = sp["timestamp"] / 1e6
    sp_vz = np.array(sp["vz"])

    gt = D["vehicle_local_position_groundtruth"]
    tg = gt["timestamp"] / 1e6
    gt_vz = np.array(gt["vz"])
    gt_z = np.array(gt["z"])

    am = D["actuator_motors"]
    tm = am["timestamp"] / 1e6
    thr = np.mean([am[f"control[{i}]"] for i in range(4)], axis=0)

    # ---- 折展时刻 ----
    if args.t0 is not None:
        t0 = args.t0
    else:
        # setpoint vz 先抬高（折展期用单独的下降率）后回落，取第一个跳变
        d = np.abs(np.diff(sp_vz))
        cand = np.where(d > 0.03)[0]
        t0 = tsv[cand[0]] if len(cand) else tsv[0]
    print(f"折展指令时刻 t0 = {t0:.3f} s")

    W0, W1 = t0 - 1.6, t0 + 8.0         # 观察窗
    rel = lambda t: t - t0

    # ---- 加速度计积分（从 t0 开始）----
    m = (ta >= t0) & (ta <= t0 + 8.0)
    ai, ti = az[m], ta[m]
    dv = (ai + 9.81) * np.diff(ti, prepend=ti[0])
    cum = np.cumsum(dv)
    print(f"折展后 0~0.6 s 内 加速度计累计注入速度 = {cum[int(np.argmin(np.abs(ti-(t0+0.6))))]:+.3f} m/s")

    # ---- 绘图 ----
    fig, ax = plt.subplots(5, 1, figsize=(13.5, 15), sharex=True,
                           gridspec_kw={"height_ratios": [1.15, 0.95, 1.0, 0.9, 0.9]})

    # ① 加速度计
    a = ax[0]
    mm = (ta > W0) & (ta < W1)
    a.plot(rel(ta[mm]), az[mm], lw=0.7, color="C5", label="加速度计 az（比力）")
    a.axhline(-9.81, color="k", ls="--", lw=1.0, label="1g 基线 −9.81（悬停）")
    a.axhline(0, color="r", ls=":", lw=1.0, label="0 = 失重")
    a.set_ylabel("加速度计 az\nm/s²")
    a.set_title("① 折展瞬间加速度计的读数（250 Hz 原始样本）", loc="left")
    a.legend(fontsize=8.5, loc="lower right", ncol=3)
    a.grid(alpha=0.3)
    a.set_ylim(-13.5, 6.5)
    # 标出 +3.70
    k = np.argmax(az[mm])
    if az[mm][k] > 0:
        a.annotate(f"+{az[mm][k]:.2f} m/s²（只持续 2 个样本 = 8 ms）",
                   xy=(rel(ta[mm][k]), az[mm][k]), xytext=(rel(ta[mm][k]) + 0.35, 5.2),
                   fontsize=9, color="C5",
                   arrowprops=dict(arrowstyle="->", color="C5", lw=1.0))
        a.plot([rel(ta[mm][k])], [az[mm][k]], "o", color="C5", ms=4)
        a.annotate("之后是 ≈50 Hz、深度逐渐变浅的单边脉冲串\n（每隔 20 ms 失重一次）",
                   xy=(rel(t0 + 0.35), -2.5), xytext=(rel(t0) + 0.9, -3.2),
                   fontsize=8.5, color="C5", va="top",
                   arrowprops=dict(arrowstyle="->", color="C5", lw=0.9))

    # ② 速度误差累积
    a = ax[1]
    a.plot(rel(ti), cum, lw=2.0, color="C1", label="∫(az+9.81)dt  加速度计累计注入")
    mm2 = (te > W0) & (te < W1)
    err = np.interp(te, tg, gt_vz)
    a.plot(rel(te[mm2]), (ekf_vz - err)[mm2], lw=1.4, color="C2",
           label="EKF vz − 真值 vz  实际速度误差")
    a.axhline(0, color="k", lw=0.8)
    a.set_ylabel("速度误差\nm/s")
    a.set_title("② 假速度是在折展头 0.11 s 内注入的，之后不再增长", loc="left")
    a.legend(fontsize=8.5, loc="lower right")
    a.grid(alpha=0.3)

    # ③ 三路 vz
    a = ax[2]
    mm3 = (tsv > W0) & (tsv < W1)
    a.plot(rel(tsv[mm3]), sp_vz[mm3], lw=2.0, color="C0", ls="--", label="指令 vz（>0 下降）")
    a.plot(rel(te[mm2]), ekf_vz[mm2], lw=1.6, color="C2", label="EKF vz（速度环的“眼睛”）")
    a.plot(rel(tg[(tg > W0) & (tg < W1)]), gt_vz[(tg > W0) & (tg < W1)],
           lw=1.6, color="C3", label="真值 vz")
    a.axhline(0, color="k", lw=0.8)
    a.set_ylabel("vz  m/s\n(>0 下降)")
    a.set_title("③ EKF 一直报“在下降”，真值却在上升 → 速度环方向被带反", loc="left")
    a.legend(fontsize=8.5, loc="upper right", ncol=3)
    a.grid(alpha=0.3)
    # 误差阴影
    a.fill_between(rel(te[mm2]), ekf_vz[mm2], err[mm2], color="C2", alpha=0.07)

    # ④ 油门 + 推力
    a = ax[3]
    mm4 = (tm > W0) & (tm < W1)
    a.plot(rel(tm[mm4]), thr[mm4], lw=1.6, color="C4", label="油门 control[0]")
    t_pre = thr[(tm > t0 - 0.7) & (tm < t0)].mean()
    a.axhline(t_pre, color="gray", ls=":", lw=1.0, label=f"折展前均值 {t_pre:.4f}")
    a.set_ylabel("油门\n(归一化)")
    a.set_ylim(t_pre - 0.02, thr[mm4].max() + 0.02)
    a2 = a.twinx()
    a2.plot(rel(tm[mm4]), (thr[mm4] / t_pre) ** 2, lw=1.2, color="C7", alpha=0.8,
            label="推力比 T/T₀ ∝ 油门²")
    a2.axhline(1.0, color="g", ls="--", lw=1.0)
    a2.set_ylabel("推力比 T/T₀", color="C7")
    a2.set_ylim(0.9, 1.5)
    l1, lb1 = a.get_legend_handles_labels()
    l2, lb2 = a2.get_legend_handles_labels()
    a.legend(l1 + l2, lb1 + lb2, fontsize=8.5, loc="lower right")
    a.set_title("④ 速度环为了“拉住下降”把油门推高，推力因此超过重量", loc="left")
    a.grid(alpha=0.3)

    # ⑤ 高度
    a = ax[4]
    mm5 = (tg > W0) & (tg < W1)
    a.plot(rel(tg[mm5]), -gt_z[mm5], lw=1.8, color="C0", label="真值高度")
    a.set_ylabel("高度\nm")
    a.set_xlabel("相对折展指令的时间 / s")
    a.set_title("⑤ 结果：折展后反而爬升 ~1.5 m", loc="left")
    a.legend(fontsize=9, loc="lower left")
    a.grid(alpha=0.3)

    # ---- 公共：折展窗口阴影 + 竖线 ----
    for a in ax:
        a.axvspan(0, 0.60, color="C3", alpha=0.11)
        a.axvline(0, color="C3", ls="--", lw=1.1)
    ax[0].annotate("折展窗口 0.60 s", xy=(0.30, 0.02), xycoords=("data", "axes fraction"),
                   ha="center", va="bottom", fontsize=9, color="C3")

    fig.suptitle("折展反升的因果链：IMU 冲击 → 假下降速度 → 速度环加油门 → 真的爬升",
                 fontsize=14)
    fig.tight_layout(rect=(0, 0, 1, 0.975))
    fig.savefig(args.out, dpi=130)
    print(f"已保存 {args.out}")


if __name__ == "__main__":
    main()
