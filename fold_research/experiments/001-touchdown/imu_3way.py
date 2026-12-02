#!/usr/bin/env python3
"""
imu_3way.py —— 三方对比：IMU 读数 / base_link 真实运动 / 整机重心真实运动

目的：判断折展时的加速度偏差到底出在哪
    A. IMU ≈ base_link 真实加速度，但 ≠ 整机重心  → IMU 装在被"软关节"吊着的 link 上
    B. IMU ≠ base_link 真实加速度                 → Gazebo 的 IMU 传感器本身有问题
    C. 三者一致                                    → 偏差在别处

数据源
    pose.txt     Gazebo /world/airground/pose/info（含 base_link 与 airground_0）
    ulog         vehicle_local_position_groundtruth（整机重心）
                 sensor_combined.accelerometer_m_s2[2]（IMU）

用法
    python3 imu_3way.py <pose_dir> <xxx.ulg>
"""

import os
import sys

import numpy as np
from pyulog import ULog

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from touchdown_analyze import parse_pose  # noqa: E402

G = 9.81


def smooth(x, k):
    k = max(3, k | 1)
    return np.convolve(x, np.ones(k) / k, "same")


def main():
    argv = [a for a in sys.argv[1:] if not a.startswith("--")]
    pose_dir, ulog_path = argv[0], argv[1]
    qv = None
    for k, a in enumerate(sys.argv[1:]):
        if a == "--t0":
            qv = sys.argv[k + 2]

    t, D = parse_pose(os.path.join(pose_dir, "pose.txt"))
    t = t - t[0]
    h_base = D["base_link"][0][:, 2]          # ENU z
    h_body = D["airground_0"][0][:, 2]

    u = ULog(ulog_path)
    U = {d.name: d.data for d in u.data_list}
    tg = U["vehicle_local_position_groundtruth"]["timestamp"] / 1e6
    h_gt = -np.array(U["vehicle_local_position_groundtruth"]["z"])
    sc = U["sensor_combined"]
    ta = sc["timestamp"] / 1e6
    az = np.array(sc["accelerometer_m_s2[2]"])

    # ---- 用高度形状把 ulog 时钟对齐到 pose 时钟： pose_t = ulog_t − lag ----
    best = (-9.0, None)
    for lag in np.arange(0.0, 150.0, 0.1):
        p = tg - lag
        ov = (p >= t[0]) & (p <= t[-1])
        if ov.sum() < 200 or (p[ov].max() - p[ov].min()) < 15:
            continue
        c = np.corrcoef(h_gt[ov], np.interp(p[ov], t, h_body))[0, 1]
        if np.isfinite(c) and c > best[0]:
            best = (c, lag)
    corr, lag = best
    print(f"时钟对齐：pose_t = ulog_t − {lag:.1f} s   (高度相关系数 {corr:.3f})")

    # 折展窗口（ulog 时间）→ pose 时间
    if qv is not None:
        t0 = float(qv)
    else:
        sp = U["vehicle_local_position_setpoint"]
        spt, spv = sp["timestamp"] / 1e6, np.array(sp["vz"])
        base = np.nanmedian(spv[spt > 45])
        idx = np.where((spt > 45) & (spv > base + 0.05) & (spv < base + 0.25))[0]
        t0 = spt[idx[0]] if len(idx) else spt[-1]
    T0, T1 = t0 - lag, t0 - lag + 0.60          # pose 时间里的折展窗口
    print(f"折展窗口：ulog {t0:.2f}~{t0 + 0.6:.2f} s  →  pose 时间 {T0:.2f}~{T1:.2f} s\n")

    # ---- 1) 高度：base_link vs 整机 ----
    m = (t >= T0 - 0.4) & (t <= T1 + 0.4)
    print("① 高度（pose 真值，ENU）")
    print(f"{'t_rel':>7}{'base_link':>12}{'airground_0':>13}{'差值':>10}")
    for d in np.arange(-0.4, 0.45, 0.1):
        k = int(np.argmin(np.abs(t - (T0 + d))))
        print(f"{d:>+7.2f}{h_base[k]:>12.4f}{h_body[k]:>13.4f}{h_base[k] - h_body[k]:>10.4f}")

    # ---- 2) 速度：Δh/Δt 与 IMU 积分 ----
    vb = np.gradient(smooth(h_base, 5), t)
    vg = np.gradient(smooth(h_body, 5), t)

    def dv(arr, tt, a, b):
        mm = (tt >= a) & (tt <= b)
        if mm.sum() < 2:
            return float("nan")
        return float(arr[mm][-1] - arr[mm][0])

    mi = (ta - lag >= T0) & (ta - lag <= T1)
    imu_dv = float(np.sum((az[mi] + G) * np.diff(ta[mi] - lag, prepend=(ta[mi] - lag)[0])))

    print("\n② 0.6 s 折展窗口内的竖直速度变化（正 = 向下）")
    print(f"  base_link 真值 Δv        = {dv(smooth(h_base, 5), t, T0, T1):+8.3f} m/s")
    print(f"  整机(airground_0) Δv     = {dv(smooth(h_body, 5), t, T0, T1):+8.3f} m/s")
    print(f"  groundtruth Δv           = {dv(h_gt, tg, t0, t0 + 0.6):+8.3f} m/s")
    print(f"  IMU 积分 ∫(az+9.81)dt    = {imu_dv:+8.3f} m/s   ← EKF 用的就是这个")

    print("\n③ 判读")
    lb = dv(smooth(h_base, 5), t, T0, T1)
    lg = dv(smooth(h_body, 5), t, T0, T1)
    if abs(lb - lg) < 0.15 and abs(imu_dv - lb) > 0.3:
        print("  → IMU 与 base_link / 整机的真实运动都差很多")
        print("    ⇒ Gazebo 的 IMU 传感器输出与刚体运动不一致（情况 B）")
    elif abs(imu_dv - lb) < 0.2 and abs(lb - lg) > 0.3:
        print("  → base_link 与整机运动不同，且 IMU 忠实反映了 base_link（情况 A）")
    else:
        print("  → 三者大体接近，偏差不在这里")

    # ---- 4) 逐点加速度（供画图/核对）----
    print("\n④ 逐点：真值加速度 vs IMU 比力")
    ab = np.gradient(vb, t)
    print(f"{'t_rel':>7}{'base_link a':>13}{'IMU(az+g)':>12}{'差':>9}")
    for d in np.arange(0.0, 0.62, 0.05):
        p = T0 + d
        kb = int(np.argmin(np.abs(t - p)))
        ka = int(np.argmin(np.abs(ta - (p + lag))))
        print(f"{d:>+7.2f}{ab[kb]:>13.2f}{az[ka] + G:>12.2f}{az[ka] + G - ab[kb]:>9.2f}")


if __name__ == "__main__":
    main()
