#!/usr/bin/env python3
"""
plot_atdbg.py —— 把模块的 ATDBG 时序画成曲线，用于分析地面速度闭环

用法
----
    python3 plot_atdbg.py /tmp/fold_xx.log [-o out.png]

画 4 个面板
-----------
  ① v_sp（指令） vs v_meas（反馈）—— 最核心：跟不跟得上
  ② 误差 v_meas − v_sp
  ③ 输出 ctrl（到轮子的归一化指令，±1）
  ④ 积分项 i 与跳变计数 jumps

跳变时刻在 ① 上打红竖线，方便判断闭环失控是不是由它引起。
"""

import argparse
import re
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

PAT = re.compile(
    r"ATDBG t=(?P<t>[\d.]+) v_sp=(?P<sp>[-+\d.]+) v_meas=(?P<vm>[-+\d.]+) "
    r"i=(?P<i>[-+\d.]+) ctrl=(?P<c>[-+\d.]+) jumps=(?P<j>\d+) arm=(?P<a>[\d.]+)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logfile")
    ap.add_argument("-o", "--out", default="atdbg.png")
    args = ap.parse_args()

    rows = []
    with open(args.logfile, "r", errors="ignore") as f:
        for line in f:
            m = PAT.search(line)
            if m:
                rows.append({k: float(v) for k, v in m.groupdict().items()})

    if len(rows) < 10:
        print(f"ATDBG 采样太少（{len(rows)} 条），无法作图。")
        return 1

    t = [r["t"] for r in rows]
    t0 = t[0]
    t = [x - t0 for x in t]
    sp = [r["sp"] for r in rows]
    vm = [r["vm"] for r in rows]
    err = [b - a for a, b in zip(sp, vm)]
    ctrl = [r["c"] for r in rows]
    integ = [r["i"] for r in rows]
    jumps = [r["j"] for r in rows]

    jump_t = [t[i] for i in range(1, len(rows)) if jumps[i] != jumps[i - 1]]

    fig, ax = plt.subplots(4, 1, figsize=(13, 11), sharex=True)

    ax[0].plot(t, sp, label="v_sp (command)", lw=1.6, color="tab:blue")
    ax[0].plot(t, vm, label="v_meas (feedback)", lw=1.2, color="tab:orange", alpha=0.9)
    for jt in jump_t:
        ax[0].axvline(jt, color="red", ls="--", lw=1.0, alpha=0.8)
    ax[0].set_ylabel("speed [m/s]")
    ax[0].set_title(f"ATDBG speed loop  —  {len(rows)} samples, {t[-1]:.1f} s, "
                    f"{len(jump_t)} EKF position jump(s) (red dashed)")
    ax[0].legend(loc="upper right")
    ax[0].grid(alpha=0.3)

    ax[1].plot(t, err, color="tab:red", lw=1.2)
    ax[1].axhline(0, color="k", lw=0.8)
    for jt in jump_t:
        ax[1].axvline(jt, color="red", ls="--", lw=1.0, alpha=0.6)
    ax[1].set_ylabel("v_meas − v_sp [m/s]")
    ax[1].grid(alpha=0.3)

    ax[2].plot(t, ctrl, color="tab:green", lw=1.2)
    ax[2].axhline(1.0, color="k", ls=":", lw=0.8)
    ax[2].axhline(-1.0, color="k", ls=":", lw=0.8)
    for jt in jump_t:
        ax[2].axvline(jt, color="red", ls="--", lw=1.0, alpha=0.6)
    ax[2].set_ylabel("ctrl (normalised)")
    ax[2].grid(alpha=0.3)

    ax[3].plot(t, integ, color="tab:purple", lw=1.2, label="integral i [m/s]")
    ax3b = ax[3].twinx()
    ax3b.step(t, jumps, where="post", color="tab:brown", lw=1.0, label="jumps")
    ax[3].set_ylabel("i [m/s]")
    ax3b.set_ylabel("jump count")
    ax[3].set_xlabel("t [s]")
    ax[3].grid(alpha=0.3)

    plt.tight_layout()
    plt.savefig(args.out, dpi=110)
    print(f"已保存 {args.out}")

    # 文字摘要
    import statistics
    print(f"\nv_sp     : mean {statistics.mean(sp):+.3f}  range "
          f"{min(sp):+.3f}..{max(sp):+.3f}")
    print(f"v_meas   : mean {statistics.mean(vm):+.3f}  range "
          f"{min(vm):+.3f}..{max(vm):+.3f}")
    print(f"|err|    : mean {statistics.mean(abs(e) for e in err):.3f}  max "
          f"{max(abs(e) for e in err):.3f}")
    print(f"ctrl     : mean {statistics.mean(ctrl):+.3f}  range "
          f"{min(ctrl):+.3f}..{max(ctrl):+.3f}")
    print(f"jumps    : {int(jumps[-1])}  时刻 {[round(x, 1) for x in jump_t]}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
