#!/usr/bin/env python3
"""
verify_boost2.py —— 扫「纵向速度 → 转向能力」曲线

为什么要扫
----------
verify_boost.py 的结果出现了意外的不对称：
    A  前进 v=+0.45 + 满舵 → Δyaw -73.8°   ✅
    B  倒车 v=-0.45 + 满舵 → Δyaw  -0.0°   ❌
    C  前进 v=+1.20 + 满舵 → Δyaw  -0.0°   ❌   （满油门时 turn_slow 后实际 0.60）
所以 GD_TURN_BOOST 的「符号跟随 fwd」很可能是错的，需要先把曲线扫出来。

方法
----
固定 boost=0（关掉伴速，避免反馈干扰），只改 throttle，roll 固定 +1.0，
每档 3 s，记录 Δyaw / 位移。正负各扫一遍。

结论用途
--------
  · 找出「转向能力最好的纵向速度区间」
  · 判断倒车方向是否天生转不了（若如此，伴速必须强制取正向）
"""

import argparse

from verify_reversible import Link
from verify_boost import measure, set_param, stop, setup, PARAM_BOOST

POS = [0.05, 0.10, 0.15, 0.20, 0.30, 0.40, 0.50, 0.65, 0.85, 1.00]
NEG = [-0.05, -0.10, -0.15, -0.20, -0.30, -0.40, -0.50, -0.65, -0.85, -1.00]

SECS = 3.0


def scan(link, values, tag):
    print(f"\n{'=' * 78}\n{tag}（roll=+1.0 固定，boost=0）\n{'=' * 78}")
    print(f"  {'throttle':>9}  {'轮速 m/s':>9}  {'Δyaw °':>8}  {'偏航率 °/s':>10}  {'位移 m':>7}")
    rows = []

    for v in values:
        r = measure(link, f"{tag} thr={v:+.2f}", v, +1.0, SECS, settle=1.2)
        stop(link, 2.5)

        if r is None:
            continue

        # 由实测电机值反算两侧轮速（m/s），比用摇杆值可靠
        m = r["motors"]
        wheel = float("nan")
        if m and len(m) == 4:
            ca = ((m[0] - 500.0) / 500.0)
            cb = ((m[1] - 500.0) / 500.0)
            wheel = abs(0.5 * (ca + cb)) * (2400.0 / 64.0) * 0.04

        rows.append((v, wheel, r["dyaw"], r["rate"], r["dist"]))
        print(f"  {v:+9.2f}  {wheel:9.3f}  {r['dyaw']:+8.1f}  {r['rate']:+10.1f}  {r['dist']:7.3f}")

    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--secs", type=float, default=SECS)
    args = ap.parse_args()

    link = Link()
    print("=" * 78)
    print("verify_boost2.py —— 纵向速度 → 转向能力 扫描")
    print("=" * 78)

    setup(link)
    set_param(link, PARAM_BOOST, 0.0)

    try:
        fwd_rows = scan(link, POS, "前进")
        rev_rows = scan(link, NEG, "倒车")
    finally:
        try:
            set_param(link, PARAM_BOOST, 0.45, settle=0.5)
            stop(link, 1.5)
        except Exception:
            pass

    print("\n" + "=" * 78)
    print("曲线汇总（|偏航率| °/s）")
    print("=" * 78)
    print(f"  {'轮速 m/s':>9}  {'前进':>10}  {'倒车':>10}")
    for (v, w, dy, rt, _), (v2, w2, dy2, rt2, _) in zip(fwd_rows, rev_rows):
        print(f"  {w:9.3f}  {rt:+10.1f}  {rt2:+10.1f}")

    best_f = max(fwd_rows, key=lambda r: abs(r[3])) if fwd_rows else None
    best_r = max(rev_rows, key=lambda r: abs(r[3])) if rev_rows else None
    print()
    if best_f:
        print(f"  前进最佳：throttle={best_f[0]:+.2f} 轮速={best_f[1]:.3f} m/s → {best_f[3]:+.1f} °/s")
    if best_r:
        print(f"  倒车最佳：throttle={best_r[0]:+.2f} 轮速={best_r[1]:.3f} m/s → {best_r[3]:+.1f} °/s")


if __name__ == "__main__":
    main()
