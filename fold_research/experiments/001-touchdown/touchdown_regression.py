#!/usr/bin/env python3
"""
touchdown_regression.py —— 触地全流程的回归判据（PASS/FAIL）

用来守住「折展反升」这条链不复现。背景见
docs/阶段总结-折展反升与导航规划.md：
    折展时 IMU 若因采样率与物理步长不匹配而混叠，会积分出假「下降」速度，
    EKF vz 符号反向 → 速度环反着加油门 → 机身反升 1.5 m → 模态切不进。
根因已修（imu_sensor.update_rate = 1000 Hz），本脚本负责「别退回去」。

判据
    ① 折展处 IMU 积分误差  ∫(az+9.81)dt − 真值Δvz   < 0.45 m/s
    ② EKF vz 跳变（states[6] 窗口内）               < 0.30 m/s
    ③ 折展后 5 s 高度变化（爬升为正）               < +0.30 m
    ④ 全飞行 IMU 积分误差中位数                      < 0.03 m/s
    ⑤ phase 0→1（断桨） 发生在进 ext1 后             < 0.70 s
    ⑥ phase 1→2（接轮） 发生在进 ext1 后             < 3.00 s
    ⑦ 落地后电机指令归零（无「桨还在转」）           是

用法
    python3 touchdown_regression.py <xxx.ulg> --px4-log /tmp/sitl.log
    返回码 0 = 全部通过；1 = 有失败项
"""

import argparse
import re
import sys

import numpy as np
from pyulog import ULog

G = 9.81

# 判据阈值
TH_IMU_ERR = 0.45      # m/s  折展窗口
TH_EKF_JUMP = 0.30     # m/s
TH_CLIMB = 0.30        # m  折展后 5 s 净爬升
TH_MEDIAN = 0.03       # m/s 全飞行
TH_CUT_S = 0.70        # s  断桨相
TH_WHEEL_S = 3.00      # s  接轮相


def find_fold_from_command(D):
    """最可靠：脚本发的是 187 DO_SET_ACTUATOR，param7=1 = 摆臂舵机。
    第一帧 = 折展开始，最后一帧 = 折展到位。"""
    vc = D.get("vehicle_command")
    if vc is None:
        return None, None
    t = vc["timestamp"] / 1e6
    cmd = np.array(vc["command"])
    p7 = np.array(vc["param7"])
    idx = np.where((cmd == 187) & (np.abs(p7 - 1.0) < 0.01))[0]
    if not len(idx):
        return None, None
    return float(t[idx[0]]), float(t[idx[-1]])


def find_fold(sp_t, sp_vz, t_min=45.0):
    """折展窗口 = setpoint vz 抬高成平台的那一段（跳过起飞段）"""
    if len(sp_t) < 10:
        return None, None
    base = float(np.nanmedian(sp_vz[sp_t > t_min])) if (sp_t > t_min).any() \
        else float(np.nanmedian(sp_vz))
    idx = np.where((sp_t > t_min) & (sp_vz > base + 0.05) & (sp_vz < base + 0.25))[0]
    if not len(idx):
        # --fold-descent 0 时 setpoint 不变化，退化为用真值找爬升起点
        return None, None
    runs, s = [], idx[0]
    for k in range(1, len(idx)):
        if idx[k] != idx[k - 1] + 1:
            runs.append((s, idx[k - 1]))
            s = idx[k]
    runs.append((s, idx[-1]))
    a, b = max(runs, key=lambda r: sp_t[r[1]] - sp_t[r[0]])
    return float(sp_t[a]), float(sp_t[b])


def find_fold_from_truth(tg, gv):
    """没有 setpoint 线索时（--fold-descent 0）：
    折展会让竖直速度出现最剧烈的一次变化，取 |d(vz)/dt| 最大处往前 0.1 s"""
    m = tg > 45.0
    if m.sum() < 50:
        return None
    t = tg[m]
    v = np.convolve(gv[m], np.ones(9) / 9, "same")
    a = np.abs(np.gradient(v, t))
    a[:30] = 0
    a[-30:] = 0
    k = int(np.argmax(a))
    return float(t[max(0, k - 5)])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ulog")
    ap.add_argument("--px4-log", default="")
    args = ap.parse_args()

    u = ULog(args.ulog)
    D = {d.name: d.data for d in u.data_list}
    res = []

    # ---------- 取数据 ----------
    sc = D["sensor_combined"]
    ta = sc["timestamp"] / 1e6
    az = np.array(sc["accelerometer_m_s2[2]"])

    gt = D["vehicle_local_position_groundtruth"]
    tg = gt["timestamp"] / 1e6
    gv = np.array(gt["vz"])
    gh = -np.array(gt["z"])

    es = D["estimator_states"]
    te = es["timestamp"] / 1e6
    ez = np.array(es["states[6]"])

    sp = D["vehicle_local_position_setpoint"]
    t0, t1 = find_fold_from_command(D)          # ① 187 指令（最可靠）
    if t0 is None:                              # ② setpoint vz 平台
        t0, t1 = find_fold(sp["timestamp"] / 1e6, np.array(sp["vz"]))
    if t0 is None:                              # ③ 真值最小二乘
        t0 = find_fold_from_truth(tg, gv)
        t1 = t0 + 0.6 if t0 is not None else None
    if t0 is None:
        print("❌ 找不到折展窗口，无法判定")
        return 1

    # ---------- ① 折展处 IMU 积分误差 ----------
    m = (ta >= t0) & (ta <= t0 + 0.6)
    imu_dv = float(np.sum((az[m] + G) * np.diff(ta[m], prepend=ta[m][0])))
    j0 = int(np.argmin(np.abs(tg - t0)))
    j1 = int(np.argmin(np.abs(tg - t0 - 0.6)))
    gt_dv = float(gv[j1] - gv[j0])
    err1 = abs(imu_dv - gt_dv)
    res.append(("① 折展处 IMU 积分误差", err1, TH_IMU_ERR, "m/s",
                f"IMU {imu_dv:+.3f} vs 真值 {gt_dv:+.3f}"))

    # ---------- ② EKF vz 跳变 ----------
    me = (te >= t0) & (te <= t0 + 0.6)
    if me.sum() > 2:
        jump = float(np.max(ez[me]) - ez[me][0])
    else:
        jump = float("nan")
    res.append(("② EKF vz 跳变", jump, TH_EKF_JUMP, "m/s", "越大越说明假速度注入"))

    # ---------- ③ 折展后 5 s 净爬升 ----------
    climb = float(gh[j1] - gh[j0]) if j1 is not None else float("nan")
    # 用 5 s 窗口（不是 0.6 s）
    j5 = int(np.argmin(np.abs(tg - t0 - 5.0)))
    climb5 = float(gh[j5] - gh[j0])
    res.append(("③ 折展后 5 s 净爬升", climb5, TH_CLIMB, "m",
                f"0.6 s 内 {climb:+.2f} m"))

    # ---------- ④ 全飞行 IMU 积分误差中位数 ----------
    errs = []
    lo = max(0.0, t0 - 15.0)
    hi = min(t0 + 6.0, tg[-1] - 0.6)
    for t in np.arange(lo, hi, 0.3):
        mm = (ta >= t) & (ta <= t + 0.6)
        if mm.sum() < 50:
            continue
        iv = float(np.sum((az[mm] + G) * np.diff(ta[mm], prepend=ta[mm][0])))
        a0 = int(np.argmin(np.abs(tg - t)))
        a1 = int(np.argmin(np.abs(tg - t - 0.6)))
        errs.append(abs(iv - (gv[a1] - gv[a0])))
    med = float(np.median(errs)) if errs else float("nan")
    res.append(("④ 全飞行 IMU 积分误差中位数", med, TH_MEDIAN, "m/s",
                f"{len(errs)} 个 0.6 s 窗口"))

    # ---------- ⑤⑥ 相变时刻 ----------
    if args.px4_log:
        phases = []
        for ln in open(args.px4_log, errors="ignore"):
            mm = re.search(r"phase\s+(-?\d+)\s*->\s*(-?\d+)\s+at t=([\d.]+)", ln)
            if mm:
                phases.append((int(mm.group(1)), int(mm.group(2)), float(mm.group(3))))
        cut = next((t for a, b, t in phases if (a, b) == (0, 1)), None)
        whl = next((t for a, b, t in phases if (a, b) == (1, 2)), None)
        res.append(("⑤ phase 0→1（断桨）", cut if cut is not None else 9e9,
                    TH_CUT_S, "s", "进 ext1 后"))
        res.append(("⑥ phase 1→2（接轮）", whl if whl is not None else 9e9,
                    TH_WHEEL_S, "s", "进 ext1 后"))

    # ---------- ⑦ 地面阶段是否真的往前开 ----------
    #
    # ⚠️ 不能用 actuator_motors.control 判「桨是否停」：进入地面模式后
    #    mux 把同一路指令改送给轮子，control 仍然非零（那是轮速指令）。
    #    改用真值：只要**在地面上**（h<0.15）前向速度冲到 0.3 m/s 以上，
    #    就同时说明 ①桨已交出控制权 ②方向没反
    #    （历史上曾因 MANUAL_CONTROL 的 z 发 0（=油门全收）→ v_sp=-0.7 倒车）。
    vn_all = np.array(gt["vx"])
    mf = (tg > t0 + 2.0) & (tg < min(t0 + 6.0, tg[-1])) & (gh < 0.15)
    if mf.sum() < 20:
        res.append(("⑦ 地面阶段前向速度", 9e9, -0.3, "m/s", "无数据（未接地或日志太短）"))
    else:
        vmax = float(np.max(vn_all[mf]))
        vmean = float(np.mean(vn_all[mf]))
        res.append(("⑦ 地面阶段前向速度峰值", -vmax, -0.3, "m/s",
                    f"峰值 {vmax:+.2f} / 均值 {vmean:+.2f}（应 > +0.3，方向正）"))

    # ---------- 汇总 ----------
    print(f"ULog: {args.ulog}")
    print(f"折展窗口: {t0:.2f} ~ {t1:.2f} s（ulog 时间）\n")
    print(f"{'判据':<26}{'实测':>10}{'阈值':>10}  结论   备注")
    print("-" * 78)
    nfail = 0
    for name, val, th, unit, note in res:
        # ⑤⑥ 是「越小越好且不能缺失」；⑦ 里 0=好
        ok = val < th
        nfail += 0 if ok else 1
        print(f"{name:<26}{val:>9.3f}{th:>10.3f}  {'✅' if ok else '❌'}   {note}")
    print("-" * 78)
    if nfail == 0:
        print(f"\n✅ 全部 {len(res)} 项通过")
        return 0
    print(f"\n❌ {nfail}/{len(res)} 项失败")
    print("   先查 imu_sensor 的 <update_rate> 是否还是 1000（= 物理步长）")
    return 1


if __name__ == "__main__":
    sys.exit(main())
