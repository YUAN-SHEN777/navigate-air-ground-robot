#!/usr/bin/env python3
"""
verify_boost4.py —— 纯 pivot 的转向增益扫描（方案 C 证伪后的补救验证）

背景
----
verify_boost3.py 结论（n=5）：
    P1 纯转向 boost=0     成功 1/5 (20%)
    P2 纯转向 boost=0.45  成功 2/5 (40%)   ← 方案C，不可靠
    P3 倒车满舵 boost=0.45 成功 0/5
    P4 满油门满舵 boost=0   成功 0/5
且 P2 里「boost 生效（前进 0.45+满舵）」的 4 次全部 Δyaw≈0，
唯一转了 32.8° 的 #5 恰恰是 boost 没生效、退化成纯 pivot 的那次。

⇒ 「伴速」方向错了，纯 pivot 才对。那么纯 pivot 只有 20% 成功率，
   说明差速幅值不够（P1 实测 ctrl 只有 ±0.082）。本脚本扫 GD_YAW_GAIN。

判据
----
每个 gain 跑 n 次纯 pivot（thr=0, roll=+1.0, boost=0）：
    成功 = |Δyaw| > 10°（3 s 内）
目标：找到成功率 ≥ 80% 的增益。找不到就说明软件层救不了，必须动机构。
"""

import argparse
import statistics

from verify_reversible import Link
from verify_boost import measure, set_param, stop, setup, PARAM_BOOST

PARAM_GAIN = "GD_YAW_GAIN"
SECS = 3.0


def run_gain(link, gain, n):
    print(f"\n{'=' * 78}\nGD_YAW_GAIN = {gain:.1f}   (纯 pivot, thr=0, roll=+1.0, boost=0, ×{n})\n{'=' * 78}")
    set_param(link, PARAM_GAIN, gain)
    vals = []

    for i in range(n):
        r = measure(link, f"gain={gain:.1f} #{i + 1}", 0.0, +1.0, SECS, settle=1.0)
        stop(link, 2.5)

        if r is not None:
            vals.append(r["dyaw"])

    if not vals:
        return None

    a = [abs(v) for v in vals]
    ok = sum(1 for v in a if v > 10)
    print(f"\n  |Δyaw| 中位={statistics.median(a):5.1f}° 最小={min(a):5.1f}° "
          f"最大={max(a):5.1f}°   成功率={ok}/{len(a)} ({100 * ok / len(a):.0f}%)")
    return vals


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-n", type=int, default=5)
    ap.add_argument("--gains", default="1.5,3.0,5.0")
    args = ap.parse_args()

    gains = [float(g) for g in args.gains.split(",")]
    link = Link()

    print("=" * 78)
    print("verify_boost4.py —— 纯 pivot 增益扫描")
    print("=" * 78)

    setup(link)
    set_param(link, PARAM_BOOST, 0.0)

    out = {}

    try:
        for g in gains:
            out[g] = run_gain(link, g, args.n)
    finally:
        try:
            set_param(link, PARAM_GAIN, 1.5, settle=0.4)
            set_param(link, PARAM_BOOST, 0.45, settle=0.4)
            stop(link, 1.5)
        except Exception:
            pass

    print("\n" + "=" * 78)
    print("增益 vs 成功率")
    print("=" * 78)
    for g, v in out.items():
        if v:
            a = [abs(x) for x in v]
            ok = sum(1 for x in a if x > 10)
            print(f"  GAIN={g:4.1f}  min={min(a):6.1f}°  median={statistics.median(a):6.1f}°  "
                  f"成功={ok}/{len(a)}")


if __name__ == "__main__":
    main()
