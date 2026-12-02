#!/usr/bin/env python3
"""
descent_during_fold.py —— 验证「边降边折」能否抵消折展引起的爬升

背景
----
实测（Gazebo 真值 + ULog）：
  折展时 4 个桨倾斜 θ → 垂直推力掉 (1−cosθ) → PX4 速度环有滞后 →
  补偿过冲，产生 **≈+0.2 m/s 的向上速度偏置**（34°）→ 悬停折展会爬 ~1 m。
  但稳态下 PX4 能把油门补回来（0.506 → 0.626，+24%，≈1/cos34°）。

假设
----
这个偏置是【速度量】，可以被同向的速度指令直接抵消：
    v_z,net = v_z,cmd + Δv_fold
所以折展时若同时指令下降，Δv_fold 就被吃掉。

本脚本
------
固定 34°、固定 0.7 s 梯形曲线，只扫「折展时的下降指令」：
    vd ∈ {0, −0.2, −0.4, −0.6} m/s

每档：爬到 2.6 m → 稳定 → 边折边降 → 观察 → 折回 → 稳定

输出：每档的
    实测 Δh（折展开始 → 折完 +1.0 s）
    期望 Δh = vd × 窗口时长（无扰动时应有的下降量）
    扰动贡献 = 实测 − 期望
找「扰动贡献 ≈ 0」的那档下降率。

用法
----
    GZ_PARTITION=fold python3 descent_during_fold.py [--descents 0,-0.2,-0.4,-0.6]
"""

import argparse
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "005-fold-sweep"))

from fold_sweep import Truth, Link, fold_to          # noqa: E402

PX4_MAIN_AUTO = 4
PX4_MAIN_OFFBOARD = 6
PX4_MAIN_POSCTL = 3

FOLD_DEG = 34.0
FOLD_S = 0.70
SPEED = 0.5
TOP = 2.60           # 每档开始前爬到的真值高度
OBSERVE = 1.5        # 折展结束后再观察多久


def climb_to(link, truth, target, vd=-0.35, timeout=25.0):
    """爬升到真值高度 target。⚠️ NED：vd 正值 = 下降，所以爬升用负值。"""
    t0 = time.time()
    while time.time() - t0 < timeout:
        lt = truth.latest()
        if lt is not None and lt[1][2] >= target:
            break
        link.pump(0.05, SPEED, 0.0, vd)
    link.pump(1.0, SPEED, 0.0, 0.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--descents", default="0,0.2,0.4,0.6",
                    help="折展时的下降率 m/s（正数 = 下降；脚本内部转成 NED 正值）")
    ap.add_argument("--out", default="/tmp/descent_fold")
    args = ap.parse_args()

    descents = [float(x) for x in args.descents.split(",") if x.strip()]
    os.makedirs(args.out, exist_ok=True)

    link = Link()
    truth = Truth(os.path.join(args.out, "pose.txt")).start()
    segs = []

    try:
        t_wait = time.time()
        while time.time() - t_wait < 40.0:
            link.pump(0.2)
            if abs(link.z) < 1.0 and link.armed is not None:
                break
        else:
            print("SITL 40 s 内未就绪")
            return 1

        link.cmd(176, 1.0, PX4_MAIN_AUTO, 2.0)
        link.pump(1.0)
        link.cmd(400, 1.0)
        link.pump(1.5)
        if link.armed is False:
            print("解锁失败")
            return 2
        link.pump(9.0)

        ok = False
        for k in range(6):
            for _ in range(20):
                link.set_vel(0.0, 0.0, 0.0)
                link.pump(0.02)
            link.cmd(176, 1.0, PX4_MAIN_OFFBOARD, 0.0)
            link.pump(0.35, 0.0, 0.0, 0.0)
            if ((link.cm >> 16) & 0xFF) == PX4_MAIN_OFFBOARD:
                ok = True
                print(f"Offboard 就绪（第 {k + 1} 次）")
                break
            print(f"  Offboard 被拒（0x{link.cm:08x}），重试…")
        if not ok:
            print("进不了 Offboard")
            return 3

        for k in range(26):
            link.pump(0.04, SPEED * k / 25, 0.0, 0.0)
        link.pump(2.0, SPEED, 0.0, 0.0)

        for vd in descents:
            print(f"\n=== 折展时下降指令 vd = {vd:+.1f} m/s ===", flush=True)
            climb_to(link, truth, TOP)
            link.pump(1.5, SPEED, 0.0, 0.0)

            lt = truth.latest()
            if lt is None or lt[1][2] < 0.40:
                print("   高度不足或真值不可用，跳过本档")
                continue
            t_sim0, h0 = lt[0], lt[1][2]

            # 边折边降：fold_to 内部按 vd 泵设定值
            fold_to(link, 0.0, FOLD_DEG, FOLD_S, SPEED, vd=vd)
            t_fold_end = truth.latest()[0]
            link.pump(OBSERVE, SPEED, 0.0, vd)
            lt = truth.latest()
            t_sim1, h1 = lt[0], lt[1][2]

            dh = h1 - h0                 # Gazebo 世界 z，向上为正
            win = t_sim1 - t_sim0
            exp = -vd * win              # 仿真里 vd>0 是下降 → 高度应减小
            print(f"   窗口 {win:.2f} s   Δh 实测 {dh:+.3f} m   无扰动预期 {exp:+.3f} m   "
                  f"扰动贡献 {dh - exp:+.3f} m")
            segs.append((vd, t_sim0, t_sim1, h0, h1, dh, exp))

            # 折回 0°（保持 vd 不变，避免再把高度搅乱）
            fold_to(link, FOLD_DEG, 0.0, FOLD_S, SPEED, vd=0.0)
            link.pump(1.5, SPEED, 0.0, 0.0)

        link.cmd(176, 1.0, PX4_MAIN_POSCTL, 0.0)
        link.pump(0.5)
        link.cmd(176, 1.0, PX4_MAIN_AUTO, 6.0)
        link.pump(7.0)
        link.cmd(400, 0.0)
        link.pump(1.0)
    finally:
        truth.stop()

    print("\n" + "=" * 74)
    print("边降边折：扰动贡献汇总（34° / 0.7 s 梯形）")
    print("=" * 74)
    print(f"{'vd指令':>9}{'窗口s':>8}{'Δh实测':>10}{'无扰动预期':>12}{'扰动贡献':>11}")
    for (vd, t0, t1, h0, h1, dh, exp) in segs:
        print(f"{vd:+9.1f}{t1 - t0:8.2f}{dh:+10.3f}{exp:+12.3f}{dh - exp:+11.3f}")
    print("\n判读：扰动贡献约等于 0 的那档 vd，就是折展过程的垂直速度前馈值。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
