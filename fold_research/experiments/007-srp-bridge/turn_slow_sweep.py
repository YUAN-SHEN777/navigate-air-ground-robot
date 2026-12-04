#!/usr/bin/env python3
"""turn_slow_sweep.py —— 摆臂 34° 下扫 GD_TURN_SLOW，找"边走边转"的甜点

要回答的问题
------------
`GD_TURN_SLOW` 控制「满舵时纵向指令被砍掉多少」：

    v_cmd = GD_MAX_SPEED · fwd · (1 − GD_TURN_SLOW · |roll|)

· 1.0（默认）→ 满舵时 v_cmd 精确归零 = **纯原地搓转**（scrub turn）
· 0.0        → 转向时完全不停车 = **边走边转**（rolling turn）

`ground_drive.cpp` 头注释里的判定（2026-10-18，`v=0.60 → 0/5`）是在
**摆臂 52°**（W/L=0.61，转向本来就废）下测的，不能直接套到 34°。
2026-12-05 已证明 34° 下纯 pivot 有 29.9 °/s，所以要重扫一遍。

为什么这件事重要
----------------
`do_land` 现在的地面段是两阶段 bang-bang（先原地转、再直行），只能走直线。
要接 SRP 的 `Mode::Ground` 弯路径，必须有**连续转向**能力：
要么边走边转，要么频繁停车转（时间代价大）。

控制变量
--------
· 摆臂固定 34°（`187 param7=1`）
· `GD_YAW_GAIN=1.5`、`GD_MAX_SPEED=1.2`、`GD_STICK_DZ=0.15` 全部复位
· 只改 `GD_TURN_SLOW`，每档用同一个（fwd, roll）指令跑 4 s
· ⚠️ `MavBackend.poll()` 里的 `dz_compensate` 与模块的 `applyStickDeadzone`
  互为逆运算，所以 `mc_fwd` / `mc_steer` 就是**真实杆量**，不用再换算

输出指标
--------
  rate_dps   偏航率（负 = 右转，与 module 约定一致）
  fwd_m      沿**初始**航向的前进距离
  lat_m      横向漂移
  radius_m   等效转弯半径 = |fwd| / |Δψ|
  speed      沿航向平均速度

用法
----
  python3 turn_slow_sweep.py                    # 起 SITL，扫 5 档
  python3 turn_slow_sweep.py --no-launch        # 复用已跑的 SITL
  python3 turn_slow_sweep.py --fwd 0.5 --secs 4
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "002-ground-drive"))

import arm_steer_ab as AB                                   # noqa: E402
from drive_controller import MavBackend, wrap_pi           # noqa: E402

ARM_DEG = 34.0
GD_YAW_GAIN = 1.5
GD_MAX_SPEED = 1.2
GD_STICK_DZ = 0.15


def measure(mav: MavBackend, fwd: float, roll: float, secs: float) -> dict:
    """施加 (fwd, roll) 共 secs 秒，返回偏航与位移指标"""
    mav.mc_fwd = 0.0
    mav.mc_steer = 0.0
    mav.pump(1.2)                       # 静止基线

    n0, e0, psi0 = mav.pose()
    psi_prev = psi0
    unwrapped = 0.0
    t0 = time.time()
    while time.time() - t0 < secs:
        mav.mc_fwd = fwd
        mav.mc_steer = roll
        mav.poll()
        unwrapped += wrap_pi(mav.psi - psi_prev)
        psi_prev = mav.psi
        time.sleep(0.05)

    mav.mc_fwd = 0.0
    mav.mc_steer = 0.0
    mav.pump(0.6)

    n1, e1, _ = mav.pose()
    dt = time.time() - t0
    dn, de = float(n1) - float(n0), float(e1) - float(e0)
    fwd_m = dn * math.cos(psi0) + de * math.sin(psi0)
    lat_m = -dn * math.sin(psi0) + de * math.cos(psi0)
    dpsi = math.degrees(unwrapped)
    return {
        "fwd_cmd": fwd, "roll_cmd": roll,
        "dpsi_deg": dpsi,
        "rate_dps": dpsi / max(dt, 1e-6),
        "fwd_m": fwd_m, "lat_m": lat_m,
        "speed": fwd_m / max(dt, 1e-6),
        "radius_m": abs(fwd_m / math.radians(dpsi)) if abs(dpsi) > 3.0 else float("nan"),
        "dt_s": dt,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="GD_TURN_SLOW 扫掠（摆臂 34°）")
    ap.add_argument("--slows", default="1.0,0.7,0.5,0.3,0.0")
    ap.add_argument("--rolls", default="",
                    help="给值则进入「舵量扫描」模式（逗号分隔），"
                         "GD_TURN_SLOW 固定为 --slow")
    ap.add_argument("--slow", type=float, default=0.0,
                    help="舵量扫描时使用的 GD_TURN_SLOW")
    ap.add_argument("--fwd", type=float, default=0.5,
                    help="纵向杆量 [0,1]（默认 0.5 → v_cmd=0.6 m/s）")
    ap.add_argument("--roll", type=float, default=1.0, help="横向杆量 [0,1]")
    ap.add_argument("--secs", type=float, default=4.0)
    ap.add_argument("--no-launch", action="store_true")
    ap.add_argument("--port", type=int, default=18570)
    ap.add_argument("--local", type=int, default=14622)
    ap.add_argument("--out", default=os.path.join(HERE, "turn_slow_sweep.json"))
    args = ap.parse_args()

    slows = [float(s) for s in args.slows.split(",") if s.strip()]
    proc = lf = None
    if not args.no_launch:
        proc, lf = AB.start_sitl("/tmp/sitl_turn_slow.log")

    rows = []
    mav = None
    try:
        mav = MavBackend(port=args.port, local=args.local)
        AB.say(f"等待 SITL 就绪（@{args.port}）…")
        if not mav.wait_ready(timeout=90.0):
            AB.say("✘ SITL 90 s 内未就绪")
            return 2
        AB.say("✔ SITL 就绪")

        for k, v in (("GD_YAW_GAIN", GD_YAW_GAIN), ("GD_MAX_SPEED", GD_MAX_SPEED),
                     ("GD_STICK_DZ", GD_STICK_DZ), ("GD_TURN_SLOW", 1.0)):
            mav.set_param(k, v)
        mav.pump(1.0)

        AB.say(f"进入 GROUND_DRIVE，摆臂 {ARM_DEG:.0f}°")
        if not AB.enter_ground_drive(mav, ARM_DEG):
            AB.say("✘ 无法进入 GROUND_DRIVE")
            return 3

        # ---- 参考点：纯 pivot（TURN_SLOW=1.0, fwd=0）----
        AB.say("\n[参考] 纯原地搓转（TURN_SLOW=1.0, fwd=0）")
        r = measure(mav, 0.0, args.roll, args.secs)
        r["turn_slow"] = 1.0
        r["tag"] = "pivot"
        rows.append(r)
        AB.say(f"  Δψ={r['dpsi_deg']:+7.1f}°  速率={r['rate_dps']:+7.2f} °/s  "
               f"位移 |{r['fwd_m']:+.3f},{r['lat_m']:+.3f}| m")

        # ---- 扫描：两种模式 ----
        #   · 默认（--rolls 不给）：只改 GD_TURN_SLOW，fwd/roll 固定
        #   · --rolls 给值：改成扫**舵量**，GD_TURN_SLOW 固定为 --slow
        #     理由：2026-12-05 实测 TURN_SLOW 从 1.0 改到 0.0，前进量仍是 0，
        #     说明满舵时纵向推力被「摩擦圆」全吃掉（yaw 占满 μN 预算），
        #     真正该扫的是**舵量**而不是「油门削减系数」。
        if args.rolls:
            mav.set_param("GD_TURN_SLOW", args.slow)
            mav.pump(0.4)
            AB.say(f"\n[扫描模式] 舵量扫描，GD_TURN_SLOW 固定 {args.slow:.2f}，"
                   f"fwd={args.fwd:.2f}")
            for ro in [float(x) for x in args.rolls.split(",") if x.strip()]:
                AB.say(f"\n[扫描] roll={ro:.2f}  TURN_SLOW={args.slow:.2f}  "
                       f"fwd={args.fwd:.2f}")
                r = measure(mav, args.fwd, ro, args.secs)
                r["turn_slow"] = args.slow
                r["tag"] = "roll"
                rows.append(r)
                rad = ("   —  " if not (r["radius_m"] == r["radius_m"])
                       else f"{r['radius_m']:.2f} m")
                AB.say(f"  Δψ={r['dpsi_deg']:+7.1f}°  速率={r['rate_dps']:+7.2f} °/s  "
                       f"前进={r['fwd_m']:+.3f} m  横漂={r['lat_m']:+.3f} m  "
                       f"速度={r['speed']:+.3f} m/s  半径={rad}")
        else:
            for s in slows:
                mav.set_param("GD_TURN_SLOW", s)
                mav.pump(0.4)
                AB.say(f"\n[扫描] GD_TURN_SLOW={s:.2f}  fwd={args.fwd:.2f}  "
                       f"roll={args.roll:.2f}")
                r = measure(mav, args.fwd, args.roll, args.secs)
                r["turn_slow"] = s
                r["tag"] = "rolling"
                rows.append(r)
                AB.say(f"  Δψ={r['dpsi_deg']:+7.1f}°  速率={r['rate_dps']:+7.2f} °/s  "
                       f"前进={r['fwd_m']:+.3f} m  横漂={r['lat_m']:+.3f} m  "
                       f"速度={r['speed']:+.3f} m/s  半径={r['radius_m']:.2f} m")

    finally:
        try:
            mav.set_param("GD_TURN_SLOW", 1.0)      # 复位，别污染后续实验
            mav.pump(0.5)
            mav.cmd(400, 0.0)
            mav.pump(1.5)
        except Exception:                          # noqa: BLE001
            pass
        if not args.no_launch:
            AB.stop_sitl(proc, lf)

    # ---- 汇总 ----
    mode_txt = ("舵量扫描" if args.rolls else "TURN_SLOW 扫描")
    AB.say(f"\n{'=' * 84}\n汇总（{mode_txt}，摆臂 {ARM_DEG:.0f}°，"
           f"fwd={args.fwd:.2f}，{args.secs:.0f} s）\n{'=' * 84}")
    col = "roll" if args.rolls else "TURN_SLOW"
    AB.say(f"  {col:>10}  {'偏航率 °/s':>11}  {'前进 m':>8}  "
           f"{'横漂 m':>8}  {'速度 m/s':>9}  {'半径 m':>7}")
    for r in rows:
        rad = "   —  " if not (r["radius_m"] == r["radius_m"]) else f"{r['radius_m']:7.2f}"
        key = r["roll_cmd"] if args.rolls else r["turn_slow"]
        AB.say(f"  {key:10.2f}  {r['rate_dps']:+11.2f}  "
               f"{r['fwd_m']:+8.3f}  {r['lat_m']:+8.3f}  {r['speed']:+9.3f}  {rad}")

    pivot = rows[0]
    AB.say(f"\n  · 纯 pivot 速率      {pivot['rate_dps']:+.2f} °/s")
    mobile = [r for r in rows if abs(r["speed"]) > 0.05]
    if mobile:
        best_m = max(mobile, key=lambda r: abs(r["rate_dps"]))
        kk = (f"roll={best_m['roll_cmd']:.2f}" if best_m["tag"] == "roll"
              else f"TURN_SLOW={best_m['turn_slow']:.2f}")
        AB.say(f"  · 能同时前进的最快一档 {kk} → {best_m['rate_dps']:+.2f} °/s"
               f"（速度 {best_m['speed']:+.3f} m/s，半径 {best_m['radius_m']:.2f} m）")
        ratio = abs(best_m["rate_dps"]) / max(abs(pivot["rate_dps"]), 1e-6)
        AB.say(f"  · 相对纯 pivot       {ratio:.2f}×")
    else:
        AB.say("  · ⚠️ 所有档位都没有有效前进（|v| ≤ 0.05 m/s）"
               "→ 摩擦圆被 yaw 吃满，需要降舵量")

    with open(args.out, "w", encoding="utf-8") as f:
        json.dump({"arm_deg": ARM_DEG, "rows": rows, "args": vars(args)},
                  f, ensure_ascii=False, indent=2)
    AB.say(f"\n结果写入 {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
