#!/usr/bin/env python3
"""
fold_imu_check.py —— 量化「折展瞬间 IMU 冲击」的指标，用于 A/B 对比

指标（全部在折展窗口内，窗口由 setpoint vz 的跳变自动定位）：
    · az 最小值 / 最大值 / 峰峰值
    · 异常样本数（az > -8 或 az < -12）
    · ∫(az+9.81)dt          ← 注入的假速度
    · EKF vz 跳变量（states[6] 在窗口内的最大变化）
    · 折展后 5 s 内的净爬升

用法
    python3 fold_imu_check.py <xxx.ulg> [more.ulg ...]
"""

import sys

import numpy as np
from pyulog import ULog


def find_fold(sp_t, sp_vz, t_min=45.0):
    """折展窗口 = setpoint vz 抬高成平台的那一段（跳过起飞段）"""
    base = float(np.nanmedian(sp_vz[sp_t > t_min])) if (sp_t > t_min).any() \
        else float(np.nanmedian(sp_vz))
    idx = np.where((sp_t > t_min) & (sp_vz > base + 0.05) & (sp_vz < base + 0.25))[0]
    if not len(idx):
        return None, None
    runs, s = [], idx[0]
    for k in range(1, len(idx)):
        if idx[k] != idx[k - 1] + 1:
            runs.append((s, idx[k - 1]))
            s = idx[k]
    runs.append((s, idx[-1]))
    a, b = max(runs, key=lambda r: sp_t[r[1]] - sp_t[r[0]])
    return float(sp_t[a]), float(sp_t[b])


def analyze(path):
    u = ULog(path)
    D = {d.name: d.data for d in u.data_list}

    sp = D["vehicle_local_position_setpoint"]
    t0, t1 = find_fold(sp["timestamp"] / 1e6, np.array(sp["vz"]))
    if t0 is None:
        print(f"{path}: 找不到折展窗口")
        return None

    sc = D["sensor_combined"]
    ta = sc["timestamp"] / 1e6
    az = np.array(sc["accelerometer_m_s2[2]"])

    m = (ta >= t0) & (ta <= t1)
    w = az[m]
    dt = np.diff(ta[m], prepend=ta[m][0])
    inj = float(np.sum((w + 9.81) * dt))
    bad = int(np.sum((w > -8.0) | (w < -12.0)))

    es = D["estimator_states"]
    te = es["timestamp"] / 1e6
    ez = np.array(es["states[6]"])
    me = (te >= t0) & (te <= t1)
    if me.sum() > 2:
        ez0 = ez[me][0]
        ezmax = ez[me].max()
        jump = float(ezmax - ez0)
    else:
        ez0 = ezmax = jump = float("nan")

    gt = D["vehicle_local_position_groundtruth"]
    tg = gt["timestamp"] / 1e6
    gh = -np.array(gt["z"])
    j0 = int(np.argmin(np.abs(tg - t0)))
    j1 = int(np.argmin(np.abs(tg - t0 - 5.0)))
    climb = float(gh[j1] - gh[j0])

    return dict(t0=t0, t1=t1, n=int(m.sum()), lo=float(w.min()), hi=float(w.max()),
                ptp=float(w.max() - w.min()), bad=bad, inj=inj,
                ez0=float(ez0), ezmax=float(ezmax), jump=jump, climb=climb)


def main():
    rows = []
    for p in sys.argv[1:]:
        r = analyze(p)
        if r:
            r["file"] = p.split("/")[-1]
            rows.append(r)

    hdr = (f"{'ulog':<14}{'折展窗':>9}{'样本':>6}{'az_min':>8}{'az_max':>8}"
           f"{'峰峰':>7}{'异常数':>7}{'∫(az+g)':>9}{'EKF vz跳':>9}{'爬升':>7}")
    print(hdr)
    print("-" * len(hdr))
    for r in rows:
        print(f"{r['file']:<14}{r['t1']-r['t0']:>9.2f}{r['n']:>6}"
              f"{r['lo']:>8.2f}{r['hi']:>8.2f}{r['ptp']:>7.2f}{r['bad']:>7d}"
              f"{r['inj']:>+9.3f}{r['jump']:>+9.3f}{r['climb']:>+7.2f}")


if __name__ == "__main__":
    main()
