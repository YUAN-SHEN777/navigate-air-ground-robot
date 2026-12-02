#!/usr/bin/env python3
"""
plot_ab.py —— at_rest / ZUPT 对照图（A=无振动底噪，B=加振动底噪）

用法
----
    python3 plot_ab.py /tmp/fold_base.log /tmp/fold_noise.log \
        [-o atdbg_ab.png] [--la 无振动] [--lb 有振动]

画 4 行 × 2 列
--------------
  左列 = A（基线）
  右列 = B（干预后）
  行① v_sp / v_meas
  行② 误差
  行③ ctrl
  行④ 积分项 i（跳变计数标在标题上）
"""

import argparse
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "Noto Sans CJK SC",
                                   "WenQuanYi Zen Hei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

PAT = re.compile(
    r"ATDBG t=(?P<t>[\d.]+) v_sp=(?P<sp>[-+\d.]+) v_meas=(?P<vm>[-+\d.]+) "
    r"i=(?P<i>[-+\d.]+) ctrl=(?P<c>[-+\d.]+) jumps=(?P<j>\d+) arm=(?P<a>[\d.]+)"
)


def load(path):
    rows = []
    with open(path, "r", errors="ignore") as f:
        for line in f:
            m = PAT.search(line)
            if m:
                rows.append({k: float(v) for k, v in m.groupdict().items()})
    if not rows:
        raise SystemExit(f"{path} 里没有 ATDBG 记录")
    return {k: [r[k] for r in rows] for k in rows[0]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log_a")
    ap.add_argument("log_b")
    ap.add_argument("-o", "--out", default="atdbg_ab.png")
    ap.add_argument("--la", default="A 基线（无振动）")
    ap.add_argument("--lb", default="B 干预（有振动）")
    args = ap.parse_args()

    fig, axes = plt.subplots(4, 2, figsize=(15, 10), sharex="row")
    for col, (path, label) in enumerate([(args.log_a, args.la),
                                        (args.log_b, args.lb)]):
        d = load(path)
        t = d["t"]
        err = [m - s for m, s in zip(d["vm"], d["sp"])]
        jumps = d["j"][-1]
        mean_err = sum(abs(e) for e in err) / len(err)

        ax = axes[0][col]
        ax.plot(t, d["sp"], "k--", lw=1.4, label="v_sp（指令）")
        ax.plot(t, d["vm"], "C0", lw=1.0, label="v_meas（EKF 反馈）")
        ax.set_title(f"{label}    jumps={int(jumps)}    |err|均值={mean_err:.3f} m/s")
        ax.set_ylabel("速度 m/s")
        ax.grid(alpha=0.3)
        ax.legend(loc="lower right", fontsize=8)

        ax = axes[1][col]
        ax.axhline(0, color="k", lw=0.8)
        ax.plot(t, err, "C3", lw=1.0)
        ax.set_ylabel("误差 m/s")
        ax.grid(alpha=0.3)

        ax = axes[2][col]
        ax.plot(t, d["c"], "C2", lw=1.0)
        ax.set_ylabel("ctrl（轮归一化）")
        ax.grid(alpha=0.3)

        ax = axes[3][col]
        ax.plot(t, d["i"], "C4", lw=1.0)
        ax.set_ylabel("积分项 i")
        ax.set_xlabel("t / s")
        ax.grid(alpha=0.3)

    fig.suptitle("at_rest / ZUPT 假设验证：加 IMU 振动底噪前后的地面速度闭环", fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(args.out, dpi=130)
    print(f"已保存 {args.out}")


if __name__ == "__main__":
    main()
