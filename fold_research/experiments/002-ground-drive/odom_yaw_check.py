#!/usr/bin/env python3
"""odom_yaw_check.py —— 离线核对：「轮速差/轮距」与「真值偏航率」的符号与增益

做法：录制 joint_state + 真值位姿到文件（不做任何实时解析），然后离线把它们
逐帧对齐，打印同一时刻的
      (vr − vl)/track      ← 轮子认为的偏航率（滚动量）
      真值偏航率            ← 实际转了多少
只有这一步干净了，才能说里程计的 ODOM_SKID 到底该是多少、符号对不对。

用法
    GZ_PARTITION=fold python3 odom_yaw_check.py [--w 0.4] [--hold 4]
"""

import argparse
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import drive_controller as D                                    # noqa: E402
from ground_calib import (Rec, SIDE9, SIDE10, WHEEL_R, WHEEL_TRACK,   # noqa: E402
                          parse_joint, parse_pose, yaw_unwrap)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--w", type=float, default=0.4, help="原地转的指令偏航率 rad/s")
    ap.add_argument("--hold", type=float, default=4.0, help="每段持续秒（墙钟）")
    ap.add_argument("--out", default="/tmp/odom_yaw_check")
    args = ap.parse_args()

    mav = D.MavBackend()
    print("进入地面模式…")
    D.enter_ground_mode(mav)
    mav.pump(0.5)
    dc = D.DriveController(mav)

    seg = {}
    rec = Rec(args.out)
    try:
        for tag, w in (("pos", +args.w), ("neg", -args.w)):
            seg[tag] = time.time()
            t0 = time.time()
            while time.time() - t0 < args.hold:
                mav.poll()
                dc.send_vehicle(0.0, w)
                time.sleep(0.05)
            dc.stop()
            mav.pump(0.5)
            seg[tag + "_end"] = time.time()
        mav.pump(0.5)
    finally:
        rec.stop()
        mav.cmd(400, 0.0)
        mav.pump(0.8)

    # ---------------- 离线核对 ----------------
    tp, xp, yp, yawp = parse_pose(os.path.join(args.out, "pose.txt"))
    tj, wj = parse_joint(os.path.join(args.out, "joint.txt"))
    if not tp or not tj:
        print("❌ 录制不全")
        return 1
    tp = np.array(tp)
    yawu = np.array(yaw_unwrap(list(yawp)))
    off = tp[0] - seg["pos"]            # 真值时间 = 墙钟 + off
    tj = np.array(tj)

    names = list(SIDE9) + list(SIDE10)
    n = min([len(tj)] + [len(wj[k]) for k in names])
    vr = np.array([0.5 * sum(wj[k][i] for k in SIDE9) * WHEEL_R for i in range(n)])
    vl = np.array([0.5 * sum(wj[k][i] for k in SIDE10) * WHEEL_R for i in range(n)])
    w_wheel = (vr - vl) / WHEEL_TRACK          # 轮子认为的偏航率（未乘 skid）

    print(f"\n录到 真值 {len(tp)} 帧 / 轮速 {len(tj)} 帧，时间偏移 {off:+.3f} s")
    print(f"\n{'t(s)':>7}{'轮速差/track':>15}{'真值偏航率':>13}{'比值':>9}"
          f"{'vr':>9}{'vl':>9}")
    for tag in ("pos", "neg"):
        a, b = seg[tag], seg[tag + "_end"]
        m = (tj >= a + off) & (tj <= b + off)
        if not m.any():
            print(f"{tag}: 没数据")
            continue
        # 取中段，避开指令起停的过渡
        idx = np.where(m)[0]
        lo, hi = int(len(idx) * 0.3), int(len(idx) * 0.7)
        sel = idx[lo:hi]
        ww = float(np.median(w_wheel[sel]))
        mt = (tp >= a + off) & (tp <= b + off)
        wt = float(np.polyfit(tp[mt], yawu[mt], 1)[0]) if mt.sum() > 3 else float("nan")
        print(f"{tag:>4}   {ww:+14.3f}{wt:+13.3f}{(wt / ww if abs(ww) > 1e-6 else float('nan')):>9.2f}"
              f"{np.median(vr[sel]):+9.3f}{np.median(vl[sel]):+9.3f}")

    print("\n判读：")
    print("  「比值」= 真值偏航率 ÷ (轮速差/轮距)，**正值**才有意义 →")
    print("      正且一致 → 直接改 ODOM_SKID 为这个值即可")
    print("      一段正一段负 → 轮速差分与真实转向不对应，里程计无法只靠轮速定航向")
    return 0


if __name__ == "__main__":
    sys.exit(main())
