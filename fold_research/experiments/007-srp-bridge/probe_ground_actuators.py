#!/usr/bin/env python3
"""probe_ground_actuators.py —— 地面档下「前进摇杆」到底驱动了轮子还是螺旋桨

背景
----
2026-12-05 用户目视反馈：落地后**轮子不转、螺旋桨在转、车往后走**。

`AirGroundMux` 按档位角把同一组 4 通道派发到「桨」或「轮」：
    gear=45°  → AIR   → control[0..3] 当作推力 → prop_speed 话题
    gear=135° → GROUND→ control[0..3] 当作轮速 → JointVelocityCmd
所以「桨在转」意味着 mux 认为自己在 AIR 档，或者根本没人给桨写 0。

本脚本同时量三样东西，用来区分几种可能：
    1. 轮子关节角（joint7~10）是否在累积 → 轮子到底有没有被驱动
    2. `/airground_0/command/prop_speed` 的 velocity 数组 → 桨收到什么指令
    3. EKF 位置（mav.pose）→ 车实际往哪儿走

判读
----
    轮 Δ≠0 + 桨=0 + 车前进      → 正常
    轮 Δ=0 + 桨≠0 + 车后退      → mux 在 AIR 档（档位角没到位）/ 无人接管
    轮 Δ≠0 + 桨=0 + 车后退      → 轮子转向反了（MC_FWD_SIGN 错）

用法
----
    GZ_PARTITION=fold python3 probe_ground_actuators.py [--fwd 0.30] [--secs 3.0]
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

ENV = dict(os.environ, GZ_PARTITION="fold")
PROP_TOPIC = "/airground_0/command/prop_speed"
JOINT_TOPIC = "/airground/joint_state"
WHEEL_JOINTS = ("joint7", "joint8", "joint9", "joint10")


# ─────────────────────────── gz 读取 ───────────────────────────
def _gz(topic: str, n: int = 1, timeout: float = 20.0) -> str:
    r = subprocess.run(["gz", "topic", "-e", "-t", topic, "-n", str(n)],
                       capture_output=True, text=True, env=ENV, timeout=timeout)
    return r.stdout


def read_joints() -> dict[str, float]:
    out: dict[str, float] = {}
    for blk in _gz(JOINT_TOPIC).split("joint {")[1:]:
        m = re.search(r'name:\s*"([^"]+)"', blk)
        p = re.search(r"axis1\s*\{[^}]*?position:\s*([-\d.eE+]+)", blk, re.S)
        if m and p:
            out[m.group(1)] = float(p.group(1))
    return out


def read_prop() -> list[float]:
    return [float(x) for x in re.findall(r"velocity:\s*([-\d.eE+]+)",
                                         _gz(PROP_TOPIC))]


def wheels(j: dict[str, float]) -> dict[str, float]:
    return {k: j[k] for k in WHEEL_JOINTS if k in j}


# ─────────────────────────── 主流程 ───────────────────────────
def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=18570)
    ap.add_argument("--local", type=int, default=14651)
    ap.add_argument("--fwd", type=float, default=0.30, help="前进摇杆 [-1,1]")
    ap.add_argument("--secs", type=float, default=3.0)
    ap.add_argument("--arm-deg", type=float, default=34.0)
    ap.add_argument("--ab-gear", action="store_true",
                   help="档位 A/B：地面档 → 空中档 → 地面档，验证路由因果")
    args = ap.parse_args()

    mav = MavBackend(port=args.port, local=args.local)
    print(f"连接 MAVLink 127.0.0.1:{args.port} …")
    if not mav.wait_ready(40):
        print(f"✘ 未就绪：armed={mav.armed} d={mav.d}")
        return 2
    print(f"✓ 就绪  armed={mav.armed} custom_mode=0x{(mav.custom_mode or 0):08x}")

    # 站位基线
    j0 = read_joints()
    p0 = read_prop()
    print(f"  初始关节：{ {k: round(v, 2) for k, v in j0.items()} }")
    print(f"  初始桨指令：{p0}")

    if not A.enter_ground_drive(mav, args.arm_deg):
        print("✘ 进不了地面档，中止")
        mav.cmd(400, 0.0)
        return 3

    # 进入地面档后再看一次（此时桨应该被 mux 写 0）
    time.sleep(1.0)
    print(f"  地面档关节：{ {k: round(v, 2) for k, v in read_joints().items()} }")
    print(f"  地面档桨指令：{read_prop()}")

    def stage(name: str, fwd: float, secs: float):
        mav.mc_fwd = fwd
        mav.mc_steer = 0.0
        js = read_joints()
        ws = wheels(js)
        ps = read_prop()
        n0, e0, _ = mav.pose()
        t_end = time.time() + secs
        while time.time() < t_end:
            mav.poll()
            time.sleep(0.02)
        js = read_joints()
        ws2 = wheels(js)
        ps2 = read_prop()
        n1, e1, psi1 = mav.pose()
        dw = {k: round(ws2[k] - ws[k], 2) for k in ws}
        rate = {k: round((ws2[k] - ws[k]) / secs, 2) for k in ws}
        dist = ((n1 - n0) ** 2 + (e1 - e0) ** 2) ** 0.5
        # 沿航向的有符号投影
        import math
        prog = (n1 - n0) * math.cos(mav.psi) + (e1 - e0) * math.sin(mav.psi)
        print(f"\n【{name}】mc_fwd={fwd:+.2f}  持续 {secs:.1f} s")
        print(f"  轮关节 Δ : {dw}")
        print(f"  轮角速度 : {rate} rad/s")
        print(f"  桨指令   : {ps} → {ps2}")
        print(f"  位移 {dist:.3f} m   沿航向 {prog:+.3f} m   ({prog / secs:+.3f} m/s)")

    mav.mc_fwd = 0.0
    mav.mc_steer = 0.0
    mav.pump(1.5)

    if args.ab_gear:
        # ── 因果 A/B：只改档位，摇杆完全一样 ──
        GEAR_WAIT = 1.8          # mux mode_travel_s=1.0，留余量
        stage("A1 地面档 前进", args.fwd, args.secs)
        mav.mc_fwd = 0.0
        mav.pump(0.8)
        mav.cmd(187, -1.0, 0, 0, 0, 0, 0, A.ACT_MODE)   # 档位 → 空中 45°
        print(f"\n>>> 档位拨到【空中】(187 param1=-1.0)，等 {GEAR_WAIT}s")
        mav.pump(GEAR_WAIT)
        print(f"    桨指令：{read_prop()}")
        stage("A2 空中档 前进", args.fwd, args.secs)
        mav.mc_fwd = 0.0
        mav.pump(0.8)
        mav.cmd(187, 1.0, 0, 0, 0, 0, 0, A.ACT_MODE)    # 档位 → 地面 135°
        print(f"\n>>> 档位拨回【地面】(187 param1=+1.0)，等 {GEAR_WAIT}s")
        mav.pump(GEAR_WAIT)
        print(f"    桨指令：{read_prop()}")
        stage("A3 地面档 前进", args.fwd, args.secs)
    else:
        stage("静止基线", 0.0, 2.0)
        stage("前进", args.fwd, args.secs)
        stage("停", 0.0, 1.5)
        stage("后退", -args.fwd, args.secs)

    # 收尾
    mav.mc_fwd = 0.0
    mav.mc_steer = 0.0
    mav.pump(1.0)
    mav.cmd(400, 0.0)
    mav.pump(0.6)
    print(f"\n收尾 armed={mav.armed}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
