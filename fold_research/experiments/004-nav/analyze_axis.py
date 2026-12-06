#!/usr/bin/env python3
"""analyze_axis.py —— 004 同轴记录分析

用法：
    python3 analyze_axis.py <record_dir> [<record_dir> ...]

对每个 record_dir 读 axis.csv，输出四路量的有效区间与峰值：
  above     最低轮缘离地间隙（0 ≈ 轮地接触）
  fold_deg  link9 实测折展角（指令 34°）
  prop_rads 4 桨平均指令转速
  wheel_ms  轮端估计线速度

只在有数据时才打印对应行，避免 nan 淹没有效信息。
"""
import os
import sys

import numpy as np


def load_axis(path):
    """读 axis.csv。

    不用 np.genfromtxt(names=True)：首行是 '#' 注释、第二行才是表头，
    genfromtxt 在 comments='#' 下会把两行都当注释，导致列数判错
    （实测报 "got 5 columns instead of 1"）。这里显式跳过注释与表头。
    """
    rows = []
    with open(path) as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith("#") or s.startswith("t,"):
                continue
            parts = s.split(",")
            if len(parts) != 5:
                continue
            try:
                rows.append([float(x) for x in parts])
            except ValueError:
                continue
    if not rows:
        return None
    a = np.array(rows)
    return dict(t=a[:, 0], above=a[:, 1], fold_deg=a[:, 2],
                prop_rads=a[:, 3], wheel_ms=a[:, 4])


def one(d):
    path = os.path.join(d, "axis.csv")
    if not os.path.exists(path):
        return None
    a = load_axis(path)
    if a is None:
        return None
    t = a["t"]
    out = {"dir": d, "n": len(t), "t_end": float(t[-1])}
    for c, thr in (("above", -1e9), ("fold_deg", 0.5),
                   ("prop_rads", 10.0), ("wheel_ms", 0.01)):
        v = a[c]
        ok = np.isfinite(v) & (v > thr)
        if ok.any():
            out[c] = dict(t0=float(t[ok].min()), t1=float(t[ok].max()),
                          peak=float(np.nanmax(v)))
        else:
            out[c] = None
    # 首次触地：above 首次 <= 0.02
    v = a["above"]
    ok = np.isfinite(v) & (v <= 0.02)
    out["touch"] = float(t[ok][0]) if ok.any() else None
    return out


def main():
    dirs = sys.argv[1:]
    if not dirs:
        print("用法: analyze_axis.py <record_dir> ...")
        return 1
    print("%-22s %6s %7s %8s %8s %8s %8s" % (
        "run", "t_end", "touch", "fold@", "prop@", "wheel@", "wheel峰"))
    print("-" * 78)
    for d in dirs:
        r = one(d)
        name = os.path.basename(d.rstrip("/"))
        if r is None:
            print("%-22s   （无 axis.csv）" % name)
            continue

        def f(k, sub):
            v = r.get(k)
            return "%.2f" % v[sub] if v else "—"

        print("%-22s %6.1f %7s %8s %8s %8s %8s" % (
            name, r["t_end"],
            "%.2f" % r["touch"] if r["touch"] is not None else "—",
            f("fold_deg", "peak"), f("prop_rads", "peak"),
            f("wheel_ms", "peak"), f("wheel_ms", "t1")))
    return 0


if __name__ == "__main__":
    sys.exit(main())
