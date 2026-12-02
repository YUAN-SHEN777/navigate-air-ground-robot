#!/usr/bin/env python3
"""
verify_boost3.py —— 重复性测试：同一个指令跑 N 次，看结果分散度

为什么必须先测这个
------------------
verify_boost2.py 的纵向速度扫描结果**完全非单调**：
    前进 0.060 m/s → -6.7 °/s
    前进 0.120 m/s → -0.1 °/s
    前进 0.390 m/s → -12.6 °/s
    前进 0.510 m/s → -4.6 °/s
    倒车 0.120 m/s → -14.3 °/s
    倒车 0.510 m/s → -22.1 °/s
同样的轮速，转向能力差 10 倍以上。

这意味着转向能力**不是纵向速度的稳态函数**，而是取决于每次停车后
残留的轮-地接触状态（stick-slip 系统的初值敏感性）。

所以任何「固定伴速值」的方案都必须先回答一个问题：
    同一指令重复 N 次，能不能每次都转？

本脚本对 4 种工况各跑 N 次：
    P1  纯转向 + boost=0       → 基准「卡死」概率
    P2  纯转向 + boost=0.45    → 方案 C 的可靠性
    P3  倒车满舵 + boost=0.45  → 倒车方向是否也可靠
    P4  纯转向 + 满油门(boost=0) → 确认高纵向速度有害

判据
----
每个工况统计 |Δyaw| 的中位数/最小值/标准差。
「可靠」= 最小值也 > 10°（3 s 内）。
"""

import argparse
import statistics

from verify_reversible import Link
from verify_boost import measure, set_param, stop, setup, PARAM_BOOST

SECS = 3.0


def repeat(link, title, throttle, steer, n):
    print(f"\n{'=' * 78}\n{title}   (thr={throttle:+.2f}, roll={steer:+.2f}, ×{n})\n{'=' * 78}")
    vals = []

    for i in range(n):
        r = measure(link, f"{title} #{i + 1}", throttle, steer, SECS, settle=1.0)
        stop(link, 2.5)

        if r is not None:
            vals.append(r["dyaw"])

    if not vals:
        print("  无有效数据")
        return None

    a = [abs(v) for v in vals]
    print(f"\n  |Δyaw| 中位={statistics.median(a):5.1f}°  "
          f"最小={min(a):5.1f}°  最大={max(a):5.1f}°  "
          f"标准差={statistics.pstdev(a):5.1f}°")
    print(f"  成功率(|Δyaw|>10°) = {100 * sum(1 for v in a if v > 10) / len(a):.0f}%")
    return vals


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-n", type=int, default=5)
    ap.add_argument("--only", default="P1,P2,P3,P4")
    args = ap.parse_args()

    only = {s.strip().upper() for s in args.only.split(",") if s.strip()}

    link = Link()
    print("=" * 78)
    print(f"verify_boost3.py —— 重复性测试 (n={args.n}, 组={sorted(only)})")
    print("=" * 78)

    setup(link)
    out = {}

    try:
        if "P1" in only:
            set_param(link, PARAM_BOOST, 0.0)
            out["P1"] = repeat(link, "P1 纯转向 boost=0（基准）", 0.0, +1.0, args.n)

        if "P2" in only:
            set_param(link, PARAM_BOOST, 0.45)
            out["P2"] = repeat(link, "P2 纯转向 boost=0.45（方案C）", 0.0, +1.0, args.n)

        if "P3" in only:
            set_param(link, PARAM_BOOST, 0.45)
            out["P3"] = repeat(link, "P3 倒车满舵 boost=0.45", -0.24, +1.0, args.n)

        if "P4" in only:
            set_param(link, PARAM_BOOST, 0.0)
            out["P4"] = repeat(link, "P4 满油门+满舵 boost=0", +1.0, +1.0, args.n)
    finally:
        try:
            set_param(link, PARAM_BOOST, 0.45, settle=0.5)
            stop(link, 1.5)
        except Exception:
            pass

    print("\n" + "=" * 78)
    print("可靠性汇总（|Δyaw| 最小 / 中位，°）")
    print("=" * 78)
    for k, v in out.items():
        if v:
            a = [abs(x) for x in v]
            print(f"  {k}: min={min(a):6.1f}  median={statistics.median(a):6.1f}  "
                  f"成功={sum(1 for x in a if x > 10)}/{len(a)}")


if __name__ == "__main__":
    main()
