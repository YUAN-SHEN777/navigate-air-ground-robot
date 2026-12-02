#!/usr/bin/env python3
"""
plot_ekf_vs_truth.py —— 「EKF 认为的」 vs 「真实的」：高度 / 速度 / 加速度

三张图，横轴统一为「相对折展指令时刻的秒数」，0 = 脚本发出折展指令

    ① 高度：EKF 原始状态 states[9]  vs  真值 groundtruth.z
    ② 速度：EKF 原始状态 states[6]  vs  真值 groundtruth.vz  vs  指令
    ③ 加速度：加速度计原始比力  vs  EKF 的 vehicle_acceleration  vs  真值 (d·vz/dt)

数据全部取自 ULog 原始 topic：
    estimator_states                 EKF2 内部状态向量（未经二次滤波）
    vehicle_local_position_groundtruth  PX4 自己记录的仿真真值
    sensor_combined                  IMU 原始（250 Hz）
    vehicle_acceleration             EKF2 输出的地系比力
    vehicle_local_position_setpoint   下发的速度指令
    actuator_motors                  油门原始值

用法
    python3 plot_ekf_vs_truth.py <xxx.ulg> --t0 62.340 [-o out.png]
"""

import argparse

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from pyulog import ULog

plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "Noto Sans CJK SC",
                                   "WenQuanYi Zen Hei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

G = 9.81


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ulog")
    ap.add_argument("--t0", type=float, default=62.340, help="折展指令时刻（ulog 秒）")
    ap.add_argument("--pre", type=float, default=2.0, help="折展前显示多少秒")
    ap.add_argument("--post", type=float, default=9.0, help="折展后显示多少秒")
    ap.add_argument("-o", "--out", default="ekf_vs_truth.png")
    args = ap.parse_args()

    u = ULog(args.ulog)
    D = {d.name: d.data for d in u.data_list}

    def T(n):
        return D[n]["timestamp"] / 1e6

    # ---------- EKF 原始状态 ----------
    es = D["estimator_states"]
    t_es = T("estimator_states")
    ekf_z_raw = -np.array(es["states[9]"])     # NED z 向下为正 → 取反得高度
    ekf_vz_raw = np.array(es["states[6]"])     # NED vz 向下为正 = 下降

    # ---------- EKF 发布值（作为对照，证明两者一致）----------
    lpn = D["vehicle_local_position"]
    t_lp = T("vehicle_local_position")
    ekf_h_pub = -np.array(lpn["z"])
    ekf_vz_pub = np.array(lpn["vz"])

    # ---------- 真值 ----------
    gt = D["vehicle_local_position_groundtruth"]
    t_gt = T("vehicle_local_position_groundtruth")
    gt_h = -np.array(gt["z"])
    gt_vz = np.array(gt["vz"])
    gt_a = np.gradient(gt_vz, t_gt)            # 运动学加速度，正 = 向下

    # ---------- IMU 原始 ----------
    sc = D["sensor_combined"]
    t_sc = T("sensor_combined")
    imu_az = np.array(sc["accelerometer_m_s2[2]"])
    imu_a = imu_az + G                          # 比力 → 运动学加速度

    # ---------- EKF 的加速度 ----------
    va = D["vehicle_acceleration"]
    t_va = T("vehicle_acceleration")
    va_a = np.array(va["xyz[2]"]) + G

    # ---------- 指令 ----------
    sp = D["vehicle_local_position_setpoint"]
    t_sp = T("vehicle_local_position_setpoint")
    sp_vz = np.array(sp["vz"])

    # ---------- 油门 ----------
    am = D["actuator_motors"]
    t_am = T("actuator_motors")
    thr = np.mean([am[f"control[{i}]"] for i in range(4)], axis=0)

    t0 = args.t0
    W0, W1 = t0 - args.pre, t0 + args.post
    rel = lambda t: t - t0

    print(f"折展指令 t0 = {t0:.3f} s，显示窗口 {W0:.1f} ~ {W1:.1f} s (ulog)")
    i0 = int(np.argmin(np.abs(t_es - t0)))
    i1 = int(np.argmin(np.abs(t_es - t0 - 5.0)))
    print(f"EKF 原始高度  t0={ekf_z_raw[i0]:.2f} m  →  +5s={ekf_z_raw[i1]:.2f} m"
          f"   (变化 {ekf_z_raw[i1] - ekf_z_raw[i0]:+.2f} m)")
    j0 = int(np.argmin(np.abs(t_gt - t0)))
    j1 = int(np.argmin(np.abs(t_gt - t0 - 5.0)))
    print(f"真值高度      t0={gt_h[j0]:.2f} m  →  +5s={gt_h[j1]:.2f} m"
          f"   (变化 {gt_h[j1] - gt_h[j0]:+.2f} m)")
    print(f"EKF 原始 vz   t0={ekf_vz_raw[i0]:+.3f} → +5s={ekf_vz_raw[i1]:+.3f}")
    print(f"真值 vz       t0={gt_vz[j0]:+.3f} → +5s={gt_vz[j1]:+.3f}")

    # ================= 绘图 =================
    fig, ax = plt.subplots(3, 1, figsize=(13.5, 12.5), sharex=True)

    # ---------- ① 高度 ----------
    a = ax[0]
    m = (t_gt > W0) & (t_gt < W1)
    a.plot(rel(t_gt[m]), gt_h[m], lw=2.2, color="C3", label="真实高度（PX4 groundtruth）")
    m2 = (t_es > W0) & (t_es < W1)
    a.plot(rel(t_es[m2]), ekf_z_raw[m2], lw=1.8, color="C0",
           label="EKF 认为的高度（原始状态 states[9]）")
    m3 = (t_lp > W0) & (t_lp < W1)
    a.plot(rel(t_lp[m3]), ekf_h_pub[m3], lw=1.0, color="C0", ls=":", alpha=0.9,
           label="（对照）EKF 发布值 vehicle_local_position.z")
    a.set_ylabel("高度  m")
    a.set_title("① 高度：真值涨了 +1.56 m，EKF 只认到 +0.82 m（少了一半）", loc="left")
    a.legend(fontsize=9, loc="lower left")
    a.grid(alpha=0.3)
    # 端点标注
    a.annotate(f"{gt_h[j0]:.2f} m", xy=(0, gt_h[j0]), xytext=(-14, 6),
               textcoords="offset points", fontsize=8.5, color="C3")
    a.annotate(f"{gt_h[j1]:.2f} m（+{gt_h[j1]-gt_h[j0]:.2f}）", xy=(5, gt_h[j1]),
               xytext=(6, 4), textcoords="offset points", fontsize=8.5, color="C3")
    a.annotate(f"{ekf_z_raw[i0]:.2f} m", xy=(0, ekf_z_raw[i0]), xytext=(-14, -14),
               textcoords="offset points", fontsize=8.5, color="C0")
    a.annotate(f"{ekf_z_raw[i1]:.2f} m（+{ekf_z_raw[i1]-ekf_z_raw[i0]:.2f}）",
               xy=(5, ekf_z_raw[i1]), xytext=(6, -14),
               textcoords="offset points", fontsize=8.5, color="C0")

    # ---------- ② 速度 ----------
    a = ax[1]
    a.plot(rel(t_gt[m]), gt_vz[m], lw=2.2, color="C3", label="真实速度 vz（groundtruth）")
    a.plot(rel(t_es[m2]), ekf_vz_raw[m2], lw=1.8, color="C0",
           label="EKF 认为的速度 vz（原始状态 states[6]）")
    a.plot(rel(t_lp[m3]), ekf_vz_pub[m3], lw=1.0, color="C0", ls=":", alpha=0.9,
           label="（对照）EKF 发布值 vehicle_local_position.vz")
    ms = (t_sp > W0) & (t_sp < W1)
    a.plot(rel(t_sp[ms]), sp_vz[ms], lw=1.8, color="C7", ls="--", label="速度指令 vz")
    a.axhline(0, color="k", lw=0.9)
    a.fill_between(rel(t_es[m2]), ekf_vz_raw[m2],
                   np.interp(t_es[m2], t_gt, gt_vz), color="C2", alpha=0.13,
                   label="偏差（EKF − 真值）")
    a.set_ylabel("vz  m/s\n(正 = 下降)")
    a.set_title("② 速度：真值已变成 −0.7（上升），EKF 却一直停在 +0.3（下降）", loc="left")
    a.legend(fontsize=9, loc="upper right", ncol=2)
    a.grid(alpha=0.3)

    # ---------- ③ 加速度 ----------
    a = ax[2]
    a.plot(rel(t_gt[m]), gt_a[m], lw=2.2, color="C3",
           label="真实加速度（d·vz/dt，groundtruth）")
    m4 = (t_va > W0) & (t_va < W1)
    a.plot(rel(t_va[m4]), va_a[m4], lw=1.8, color="C0",
           label="EKF 认为的加速度（vehicle_acceleration.xyz[2]+g）")
    m5 = (t_sc > W0) & (t_sc < W1)
    a.plot(rel(t_sc[m5]), imu_a[m5], lw=0.6, color="C5", alpha=0.75,
           label="IMU 原始比力 + g（250 Hz）")
    a.axhline(0, color="k", lw=0.9)
    a.set_ylabel("竖直加速度  m/s²\n(正 = 向下)")
    a.set_xlabel("相对折展指令的时间  / s")
    a.set_title("③ 加速度：折展瞬间 IMU 比力冲到 +3.7（= 向下加速 13.5 m/s²），EKF 照着它积分", loc="left")
    a.legend(fontsize=9, loc="lower right", ncol=3)
    a.grid(alpha=0.3)
    a.set_ylim(-6, 6)
    a.annotate("IMU 尖峰被截断\n(+3.7 → 运动学 +13.5 m/s²)",
               xy=(0.004, 5.6), xytext=(0.45, 3.6), fontsize=8.5, color="C5",
               arrowprops=dict(arrowstyle="->", color="C5", lw=0.9))
    a.annotate("真实加速度只有 −2.5\n（向上）",
               xy=(0.28, -2.4), xytext=(1.1, -4.6), fontsize=8.5, color="C3",
               arrowprops=dict(arrowstyle="->", color="C3", lw=0.9))

    # ---------- 公共装饰 ----------
    for a in ax:
        a.axvspan(0, 0.60, color="C3", alpha=0.10)
        a.axvline(0, color="C3", ls="--", lw=1.2)
    ax[0].text(0.30, 0.03, "折展窗口 0.6 s", transform=ax[0].get_xaxis_transform(),
               ha="center", va="bottom", fontsize=9, color="C3")

    fig.suptitle("EKF 认为的 vs 真实的 —— 高度 / 速度 / 加速度（数据源：ULog 原始 topic）",
                 fontsize=14)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(args.out, dpi=130)
    print(f"已保存 {args.out}")


if __name__ == "__main__":
    main()
