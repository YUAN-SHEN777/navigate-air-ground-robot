#!/usr/bin/env python3
"""probe_speed_calib.py —— 用 Gazebo 真值标定「摇杆 → 地面速度」

为什么需要
----------
2026-12-05 提速后实测：`mc_fwd=0.257`（理论上 = 0.36 m/s @ AT_MAX_SPEED 1.4）
实际跑出 **0.68 m/s（1.9 倍）**。而 EKF 在地面会冻结/跳变，不能用来算速度
（repo 记录：每 ~8 s 冻 3~5 s，再跳 2.5 m）。

所以这里**一律用 Gazebo 真值** `/world/<world>/pose/info` 的 `airground_0`
位置差分算速度，逐个摇杆值量一遍，反推真实的 `AT_MAX_SPEED`。

用法
----
    GZ_PARTITION=fold python3 probe_speed_calib.py --world airground_obstacles
    GZ_PARTITION=fold python3 probe_speed_calib.py --sign -1   # 向西开（靠墙时用）
"""

from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "002-ground-drive"))
sys.path.insert(0, HERE)

from drive_controller import MavBackend, dz_compensate  # noqa: E402
import arm_steer_ab as A                                 # noqa: E402

ENV = dict(os.environ, GZ_PARTITION=os.environ.get("GZ_PARTITION", "fold"))


def truth_enu(world: str):
    """Gazebo 真值 → (x_east, y_north, z_up)，读不到返回 None"""
    topic = f"/world/{world}/pose/info"
    try:
        out = subprocess.run(["gz", "topic", "-e", "-t", topic, "-n", "1"],
                             capture_output=True, text=True, env=ENV,
                             timeout=20).stdout
    except Exception:
        return None
    for blk in out.split("pose {")[1:]:
        m = re.search(r'name:\s*"([^"]+)"', blk)
        if not m or m.group(1) != "airground_0":
            continue
        p = re.search(r"position\s*\{([^}]*)\}", blk, re.S)
        if not p:
            continue
        d = dict(re.findall(r"([xyz]):\s*([-\d.eE+]+)", p.group(1)))
        return (float(d.get("x", 0.0)), float(d.get("y", 0.0)),
                float(d.get("z", 0.0)))
    return None


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default="airground_obstacles")
    ap.add_argument("--port", type=int, default=18570)
    ap.add_argument("--local", type=int, default=14661)
    ap.add_argument("--arm-deg", type=float, default=34.0)
    ap.add_argument("--secs", type=float, default=2.5)
    ap.add_argument("--sign", type=float, default=-1.0,
                    help="-1 = 向西开（默认，车通常在场地东侧）；+1 = 向东")
    ap.add_argument("--sticks", default="0.10,0.20,0.257,0.36,0.50")
    args = ap.parse_args()

    p0 = truth_enu(args.world)
    if p0 is None:
        print(f"✘ 读不到 /world/{args.world}/pose/info 里的 airground_0")
        return 2
    print(f"真值起点 ENU x={p0[0]:+.3f} y={p0[1]:+.3f} z={p0[2]:.3f}")

    mav = MavBackend(port=args.port, local=args.local)
    print(f"连接 MAVLink @{args.port} …")
    if not mav.wait_ready(40):
        print(f"✘ 未就绪 armed={mav.armed} d={mav.d}")
        return 3
    if not A.enter_ground_drive(mav, args.arm_deg):
        print("✘ 进不了地面档")
        mav.cmd(400, 0.0)
        return 4

    mav.mc_fwd = 0.0
    mav.mc_steer = 0.0
    mav.pump(1.0)

    print(f"\n{'mc_fwd':>8} {'实测位移':>9} {'真值速度':>9} "
          f"{'反推 AT_MAX_SPEED':>18}")
    rows = []
    for s in [float(x) for x in args.sticks.split(",")]:
        stick = args.sign * s
        # 摇杆 → 模块 fwd：先过死区补偿（MavBackend.poll 里会再做一次）
        p1 = truth_enu(args.world)
        if p1 is None:
            print("  ✘ 真值读取失败，中止")
            break
        mav.mc_fwd = stick
        t_end = time.time() + args.secs
        while time.time() < t_end:
            mav.poll()
            time.sleep(0.02)
        p2 = truth_enu(args.world)
        if p2 is None:
            break
        du = ((p2[0] - p1[0]) ** 2 + (p2[1] - p1[1]) ** 2) ** 0.5
        v = du / args.secs
        # 模块内部：fwd = dz_compensate(stick) 再被死区逆映射回 stick
        implied = v / abs(stick) if abs(stick) > 1e-6 else float("nan")
        rows.append((stick, du, v, implied))
        print(f"{stick:>8.3f} {du:>9.3f} {v:>9.3f} {implied:>18.3f}")

    mav.mc_fwd = 0.0
    mav.mc_steer = 0.0
    mav.pump(1.0)
    mav.cmd(400, 0.0)
    mav.pump(0.5)

    if len(rows) >= 2:
        ks = [r[3] for r in rows if r[3] == r[3]]
        print(f"\n反推 AT_MAX_SPEED：均值 {sum(ks) / len(ks):.3f}"
              f"（范围 {min(ks):.3f}~{max(ks):.3f}）")
        print("  说明：AT_MAX_SPEED = fwd=1 时的线速度，所以上面最后一列"
              "≈ AT_MAX_SPEED。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
