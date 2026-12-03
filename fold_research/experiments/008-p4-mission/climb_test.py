#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""008-C —— 斜坡爬坡测试（PX4 SITL 侧）

## 问题

20° 斜坡，这台车能不能爬上去？

## 方法

1. 用 `gz set_pose` 把机器人放到坡前 1 m（x=21，坡从 x=22 起）
2. 摆臂 52°（轮盘立起的地面行驶位，187 param7=1 param1=1.0）
3. 模式 135°（地面，187 param7=2 param1=1.0）
4. 切 AUTO.EXTERNAL1，`mc_fwd=1.0` 全速前进
5. 采样 Gazebo 真值位姿 25 s

## 判据

- **爬上去**：终点高度 z > 1.0 m（坡顶 1.80 m）且 x 超过坡顶 (26.7)
- **爬不上**：z 长时间停在某个值不再上升，或 pitch 超限
- 采样里要能看到 pitch 明显为负（车头抬起，约 −20°）

用法（SITL 需已在跑）：
    python3 climb_test.py [--angle 20] [--speed 1.0]
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "002-ground-drive"))
sys.path.insert(0, HERE)

from drive_controller import (  # noqa: E402
    MavBackend, PX4_CUSTOM_MAIN_AUTO, PX4_CUSTOM_SUB_EXTERNAL1,
)

WORLD = os.environ.get("P4_WORLD", "p4_mission")
PART = os.environ.get("GZ_PARTITION", "fold")
MODEL = "airground_0"

CMD_ARM = 400
CMD_SET_MODE = 176
CMD_DO_SET_ACTUATOR = 187


def say(msg: str) -> None:
    print(f"[008C] {msg}", flush=True)


def gz_pose6() -> tuple | None:
    """读 Gazebo 真值位姿 → (x, y, z, roll, pitch, yaw)（弧度，ENU）"""
    try:
        out = subprocess.run(
            ["gz", "topic", "-e", "-t", f"/world/{WORLD}/pose/info", "-n", "1"],
            capture_output=True, text=True, timeout=15,
            env=dict(os.environ, GZ_PARTITION=PART)).stdout
    except Exception:
        return None
    for blk in out.split("pose {")[1:]:
        if f'name: "{MODEL}"' not in blk:
            continue
        p = re.search(r"position\s*\{(.*?)\}", blk, re.S)
        q = re.search(r"orientation\s*\{(.*?)\}", blk, re.S)
        if not p or not q:
            continue

        def g(block, k):
            m = re.search(rf"{k}:\s*(-?[\d.eE+\-]+)", block)
            return float(m.group(1)) if m else float("nan")

        qx, qy, qz, qw = (g(q.group(1), k) for k in ("x", "y", "z", "w"))
        roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        return (g(p.group(1), "x"), g(p.group(1), "y"), g(p.group(1), "z"),
                roll, pitch, yaw)
    return None


def gz_set_pose(x: float, y: float, z: float) -> bool:
    req = (f'name: "{MODEL}", position: {{x: {x}, y: {y}, z: {z}}}, '
           f'orientation: {{w: 1.0}}')
    try:
        r = subprocess.run(
            ["gz", "service", "-s", f"/world/{WORLD}/set_pose",
             "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
             "--timeout", "3000", "--req", req],
            capture_output=True, text=True, timeout=15,
            env=dict(os.environ, GZ_PARTITION=PART))
        return "true" in (r.stdout or "").lower()
    except Exception:
        return False


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--angle", type=float, default=20.0, help="坡角（仅用于报告/判据）")
    ap.add_argument("--speed", type=float, default=1.0, help="前进指令 -1..1")
    ap.add_argument("--duration", type=float, default=25.0)
    ap.add_argument("--start-x", type=float, default=21.0, help="坡前起点 x（坡从 22 起）")
    ap.add_argument("--slope-start", type=float, default=22.0)
    ap.add_argument("--slope-len", type=float, default=5.0)
    args = ap.parse_args()

    z_top = args.slope_len * math.tan(math.radians(args.angle))
    say(f"世界 {WORLD}  坡 {args.angle}°  坡顶高 {z_top:.2f} m  "
        f"全速 {args.speed}")

    # ---- 1. 放到坡前 ----
    if not gz_set_pose(args.start_x, 0.0, 0.3):
        say("❌ set_pose 失败")
        return 2
    time.sleep(3)
    p0 = gz_pose6()
    say(f"接管点: x={p0[0]:.2f} z={p0[2]:.3f} pitch={math.degrees(p0[4]):+.1f}°"
        if p0 else "⚠️ 读不到位姿")

    # ---- 2. 连 MAVLink ----
    mav = MavBackend(port=18570, local=14564)
    if not mav.wait_ready(timeout=60):
        say("❌ 等不到 PX4")
        return 2
    # ⚠️ 必须等 EKF 收敛才能解锁：实测 set_pose 后立刻解锁会被
    #    `Arming denied: Resolve system health failures first` 拒掉，
    #    而模块里一直是 arm=0.0（v_sp 有值但 v_meas=0，看起来像"车不动"）。
    say("PX4 已就绪，等 EKF 收敛 15 s…")
    mav.pump(15.0)

    # ---- 3. 先切模式，再解锁，最后切档 ----
    # ⚠️ 顺序很重要：实测「先解锁再切模式」时模块里一直是 arm=0.0，
    #    轮子完全不转（v_sp=1.2 但 v_meas=0）。PX4 在 EXTERNAL1 这类
    #    自定义模式下才认这套地面驱动指令，所以必须先把模式切过去。
    mav.cmd(CMD_SET_MODE, 1.0, PX4_CUSTOM_MAIN_AUTO, PX4_CUSTOM_SUB_EXTERNAL1)
    mav.pump(1.0)
    for attempt in range(4):
        mav.cmd(CMD_ARM, 1.0)                  # 解锁（多重试几次）
        mav.pump(0.8)
        say(f"  解锁尝试 {attempt + 1}")
    mav.cmd(CMD_DO_SET_ACTUATOR, 1.0, 0, 0, 0, 0, 0, 1)   # 摆臂 52°（轮盘立起）
    mav.pump(1.5)
    mav.cmd(CMD_DO_SET_ACTUATOR, 1.0, 0, 0, 0, 0, 0, 2)   # 模式 → 地面 135°
    mav.pump(2.0)
    say("已切 AUTO.EXTERNAL1 / 解锁 / 摆臂52° / 地面135°")

    # ---- 4. 前进 + 采样 ----
    mav.mc_fwd = args.speed
    rows = []
    t0 = time.time()
    while time.time() - t0 < args.duration:
        mav.poll()
        p = gz_pose6()
        if p:
            rows.append({"t": round(time.time() - t0, 2),
                         "x": round(p[0], 3), "y": round(p[1], 3), "z": round(p[2], 3),
                         "roll_deg": round(math.degrees(p[3]), 2),
                         "pitch_deg": round(math.degrees(p[4]), 2)})
        time.sleep(0.5)

    mav.mc_fwd = 0.0
    mav.pump(0.6)
    say(f"采样 {len(rows)} 点")

    # ---- 5. 分析 ----
    if not rows:
        say("❌ 没采到位姿")
        return 2
    xs = [r["x"] for r in rows]
    zs = [r["z"] for r in rows]
    ps = [r["pitch_deg"] for r in rows]
    moved = xs[-1] - xs[0]
    climbed = max(zs) - min(zs)
    reached_top = xs[-1] > (args.slope_start + args.slope_len * 0.9)
    ok = bool(zs[-1] > 0.8 * z_top and reached_top)

    print("\n" + "=" * 70)
    print(f"  {'✅ 爬上去了' if ok else '❌ 没爬上去'}")
    print(f"  起点 x={xs[0]:.2f} z={zs[0]:.3f}   终点 x={xs[-1]:.2f} z={zs[-1]:.3f}")
    print(f"  水平位移 {moved:+.2f} m   高度变化 {climbed:+.2f} m")
    print(f"  pitch 范围 {min(ps):+.1f}° ~ {max(ps):+.1f}°（坡角 −{args.angle}°）")
    print(f"  坡顶高 {z_top:.2f} m，需 x > {args.slope_start + args.slope_len*0.9:.1f}")
    print("=" * 70)
    print(f"\n{'t(s)':>6}{'x':>8}{'z':>7}{'pitch':>8}")
    for r in rows[::max(1, len(rows) // 15)]:
        print(f"{r['t']:>6.1f}{r['x']:>8.2f}{r['z']:>7.3f}{r['pitch_deg']:>8.1f}°")

    out = os.path.join(HERE, "results", f"climb_{int(args.angle)}deg.json")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w", encoding="utf-8") as f:
        json.dump({"angle_deg": args.angle, "ok": ok, "rows": rows,
                   "summary": {"x0": xs[0], "x1": xs[-1], "z1": zs[-1],
                               "climbed_m": climbed, "z_top_m": z_top}},
                  f, ensure_ascii=False, indent=2)
    say(f"已写出 {out}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
