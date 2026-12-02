#!/usr/bin/env python3
"""
analyze_atdbg.py —— 从 SITL stdout 里提取 ATDBG 时序并做统计

用法
----
    python3 analyze_atdbg.py /tmp/fold_xx.log [--since 30] [--window 6]

输出
----
  · 采样点数、时长
  · v_meas 的异常值（|v_meas| > 2 m/s 的帧数与时刻）
  · jumps 计数与跳变发生的时刻
  · 按窗口统计 v_sp / v_meas 的均值与误差（用来判断是否真在跟）
"""

import argparse
import re
import statistics
import sys

PAT = re.compile(
    r"ATDBG t=(?P<t>[\d.]+) v_sp=(?P<sp>[-+\d.]+) v_meas=(?P<vm>[-+\d.]+) "
    r"i=(?P<i>[-+\d.]+) ctrl=(?P<c>[-+\d.]+) jumps=(?P<j>\d+) arm=(?P<a>[\d.]+)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logfile")
    ap.add_argument("--since", type=float, default=0.0, help="只看 t 之后的数据")
    ap.add_argument("--window", type=float, default=6.0, help="统计窗口(s)")
    args = ap.parse_args()

    rows = []
    with open(args.logfile, "r", errors="ignore") as f:
        for line in f:
            m = PAT.search(line)
            if m:
                r = {k: float(v) for k, v in m.groupdict().items()}
                if r["t"] >= args.since:
                    rows.append(r)

    if not rows:
        print("没找到 ATDBG 行。检查：① AT_LOG_HZ > 0 ② 模块处于 WHEEL 阶段")
        return 1

    print(f"样本 {len(rows)} 条，t = {rows[0]['t']:.2f} → {rows[-1]['t']:.2f} s "
          f"（{rows[-1]['t'] - rows[0]['t']:.1f} s）")

    # 异常速度
    bad = [r for r in rows if abs(r["vm"]) > 2.0]
    print(f"\n|v_meas| > 2 m/s 的帧：{len(bad)}")
    for r in bad[:10]:
        print(f"   t={r['t']:8.2f}  v_meas={r['vm']:+8.2f}  v_sp={r['sp']:+.2f}  "
              f"jumps={int(r['j'])}")

    # 跳变
    jmax = int(rows[-1]["j"])
    print(f"\n跳变计数 jumps = {jmax}")
    if jmax:
        prev = int(rows[0]["j"])
        for r in rows:
            j = int(r["j"])
            if j != prev:
                print(f"   t={r['t']:8.2f}  jumps {prev} → {j}  (v_meas={r['vm']:+.2f})")
                prev = j

    # 分窗统计
    print(f"\n=== 分窗统计（{args.window:.0f} s）===")
    print(f"{'窗口(s)':>14} {'v_sp均':>8} {'v_meas均':>9} {'v_meas极差':>11} "
          f"{'ctrl均':>8} {'误差':>8}")
    t0 = rows[0]["t"]
    t = t0
    while t < rows[-1]["t"]:
        seg = [r for r in rows if t <= r["t"] < t + args.window]
        if seg:
            sp = statistics.mean(r["sp"] for r in seg)
            vm = statistics.mean(r["vm"] for r in seg)
            rng = max(r["vm"] for r in seg) - min(r["vm"] for r in seg)
            c = statistics.mean(r["c"] for r in seg)
            print(f"{t - t0:6.0f}–{t - t0 + args.window:<6.0f} {sp:8.3f} {vm:9.3f} "
                  f"{rng:11.3f} {c:8.3f} {vm - sp:+8.3f}")
        t += args.window

    return 0


if __name__ == "__main__":
    sys.exit(main())
