#!/usr/bin/env python3
"""
ulog_vs_truth.py —— 把 PX4 的 EKF 状态和 Gazebo 真值放同一条时间轴对比

用途：回答“EKF 为什么会有假数据”。同时打印状态重置计数、
创新门限拒绝、land detector 状态等，定位是哪一类误差。

用法
----
    python3 ulog_vs_truth.py <xxx.ulg> <pose.txt> [-o cmp.png]
"""

import argparse
import re

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from pyulog import ULog

plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "Noto Sans CJK SC",
                                   "WenQuanYi Zen Hei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


def load_pose(path):
    txt = open(path, errors="ignore").read()
    chunks = re.split(r"\nheader \{", "\n" + txt)[1:]
    T, P = [], []
    for ch in chunks:
        m = re.search(r"stamp\s*\{\s*sec:\s*(-?\d+)\s*nsec:\s*(-?\d+)", ch)
        pm = re.search(r'\npose \{\s*name:\s*"airground_0"(.*?)\n\}', ch, re.S)
        if not m or not pm:
            continue
        b = pm.group(1)

        def g(sec, key, dflt):
            s = re.search(sec + r"\s*\{(.*?)\}", b, re.S)
            if not s:
                return dflt
            mm = re.search(key + r":\s*(-?[\d.eE+\-]+)", s.group(1))
            return float(mm.group(1)) if mm else dflt

        T.append(int(m.group(1)) + int(m.group(2)) * 1e-9)
        P.append([g("position", "x", 0.0), g("position", "y", 0.0),
                  g("position", "z", 0.0)])
    t = np.array(T)
    return t - t[0], np.array(P)


def snap(u, name):
    for d in u.data_list:
        if d.name == name:
            return d.data
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ulog")
    ap.add_argument("pose")
    ap.add_argument("-o", "--out", default="ulog_cmp.png")
    args = ap.parse_args()

    u = ULog(args.ulog)
    lpn = snap(u, "vehicle_local_position")
    esf = snap(u, "estimator_status_flags")
    es = snap(u, "estimator_status")
    lnd = snap(u, "vehicle_land_detected")
    gps = snap(u, "sensor_gps")
    lpsp = snap(u, "vehicle_local_position_setpoint")

    tk = lpn["timestamp"] / 1e6
    ekf_vn = lpn.get("vx")
    ekf_ve = lpn.get("vy")
    ekf_vd = lpn.get("vz")

    # 真值：ENU -> NED（north = enu_y, east = enu_x, down = -enu_z）
    tp, pos = load_pose(args.pose)
    vN = np.gradient(pos[:, 1], tp)
    vE = np.gradient(pos[:, 0], tp)
    vD = -np.gradient(pos[:, 2], tp)

    # ---- 用垂直速度互相关对齐两套时钟 ----
    # ULog 从 PX4 启动算起，pose 从录制器启动算起，所以 pose 时间 = ulog 时间 − 偏移，
    # 偏移一般在 20~60 s。限制搜索范围 + 要求重叠 ≥25 s，否则会抓到假峰。
    best, best_lag = -1e9, None
    for lag in np.arange(0.0, 70.0, 0.2):
        tp_al = tk - lag
        ov = (tp_al >= tp[0]) & (tp_al <= tp[-1])
        if ov.sum() < len(tk) * 0.25 or (tp_al[ov].max() - tp_al[ov].min()) < 25:
            continue
        idx_ = np.clip(np.searchsorted(tp, tp_al), 0, len(tp) - 1)
        a = ekf_vd[ov]
        b = vD[idx_[ov]]
        ok = ~np.isnan(a)
        if ok.sum() < 100:
            continue
        c = -np.nanmean((a[ok] - b[ok]) ** 2)
        if c > best:
            best, best_lag = c, lag
    if best_lag is None:
        print("无法对齐时钟，退出")
        return
    print(f"时钟对齐：pose 时间 = ulog 时间 − {best_lag:.1f} s")

    idx = np.clip(np.searchsorted(tp, tk - best_lag), 0, len(tp) - 1)
    valid = (tk - best_lag >= tp[0]) & (tk - best_lag <= tp[-1])
    print(f"重叠区间：ulog {tk[valid][0]:.1f} ~ {tk[valid][-1]:.1f} s"
          f"（共 {valid.sum()} 个样本）")

    # ---- 逐段误差 ----
    err_n = ekf_vn - vN[idx]
    err_d = ekf_vd - vD[idx]
    err_n = np.where(valid, err_n, np.nan)
    err_d = np.where(valid, err_d, np.nan)
    print("\n" + "=" * 74)
    print("EKF vs 真值（水平北向 vn / 垂直 vd）")
    print("=" * 74)
    print(f"vn  误差：均值 {np.nanmean(err_n):+.3f}   RMS {np.sqrt(np.nanmean(err_n**2)):.3f}"
          f"   最大 {np.nanmax(np.abs(err_n)):.3f} m/s")
    print(f"vd  误差：均值 {np.nanmean(err_d):+.3f}   RMS {np.sqrt(np.nanmean(err_d**2)):.3f}"
          f"   最大 {np.nanmax(np.abs(err_d)):.3f} m/s")
    print(f"真值 |vD| 最大 {np.nanmax(np.abs(vD[idx[valid]])):.3f} m/s，"
          f"EKF |vd| 最大 {np.nanmax(np.abs(ekf_vd[valid])):.3f} m/s")

    # 逐 5 s 看
    print(f"\n{'t(ulog)':>9}{'EKF vn':>9}{'真值 vn':>9}{'err':>8}"
          f"{'EKF vd':>9}{'真值 vd':>9}{'err':>8}")
    for t0 in np.arange(tk[valid][0], tk[valid][-1], 5):
        k = int(np.argmin(np.abs(tk - t0)))
        if not valid[k]:
            continue
        print(f"{tk[k]:9.1f}{ekf_vn[k]:+9.3f}{vN[idx[k]]:+9.3f}{err_n[k]:+8.3f}"
              f"{ekf_vd[k]:+9.3f}{vD[idx[k]]:+9.3f}{err_d[k]:+8.3f}")

    # ---- 状态重置 / 创新拒收 ----
    print("\n" + "=" * 74)
    print("EKF 内部事件（判断“假数据”来自哪里）")
    print("=" * 74)
    if esf is not None:
        keys = [k for k in esf.keys() if "reset" in k or "changes" in k]
        for k in sorted(keys):
            v = esf[k]
            if np.ptp(v) > 0:
                print(f"  {k}: {v[0]:.0f} → {v[-1]:.0f}   （变化 {v[-1] - v[0]:.0f}）")
            else:
                print(f"  {k}: 恒为 {v[0]:.0f}")
    if es is not None:
        for k in ("pos_horiz_ratio", "pos_vert_ratio", "hgt_innov",
                  "vel_test_ratio", "hgt_test_ratio"):
            v = es.get(k)
            if v is None or np.all(np.isnan(v)):
                continue
            print(f"  {k}: 最大 {np.nanmax(np.abs(v)):.3f}")
    if lnd is not None:
        for k in ("landed", "at_rest"):
            if k in lnd:
                v = lnd[k].astype(int)
                ch = int(np.sum(np.abs(np.diff(v)) > 0))
                print(f"  land_detected.{k}: 变化 {ch} 次，最终 {v[-1]}")
    if gps is not None:
        print(f"  GPS fix_type 唯一值 {sorted(set(gps['fix_type'].tolist()))}"
              f"   卫星 {int(np.nanmax(gps.get('satellites_used', [0])))}")

    # ---- 绘图 ----
    fig, ax = plt.subplots(3, 1, figsize=(13, 9), sharex=True)
    ax[0].plot(tk, vN[idx], "k--", lw=1.2, label="真值 vn")
    ax[0].plot(tk, ekf_vn, "C0", lw=1.0, label="EKF vn")
    ax[0].set_ylabel("北向速度 m/s")
    ax[0].legend(fontsize=8)
    ax[0].grid(alpha=0.3)

    ax[1].plot(tk, vD[idx], "k--", lw=1.2, label="真值 vd")
    ax[1].plot(tk, ekf_vd, "C2", lw=1.0, label="EKF vd")
    ax[1].set_ylabel("垂直速度 m/s")
    ax[1].legend(fontsize=8)
    ax[1].grid(alpha=0.3)

    ax[2].plot(tk, err_n, "C3", lw=0.9, label="vn 误差")
    ax[2].plot(tk, err_d, "C4", lw=0.9, label="vd 误差")
    ax[2].axhline(0, color="k", lw=0.6)
    ax[2].set_ylabel("EKF − 真值 / m/s")
    ax[2].set_xlabel("t / s（PX4 时间）")
    ax[2].legend(fontsize=8)
    ax[2].grid(alpha=0.3)

    fig.suptitle("EKF 与 Gazebo 真值对照", fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(args.out, dpi=130)
    print(f"\n已保存 {args.out}")


if __name__ == "__main__":
    main()
