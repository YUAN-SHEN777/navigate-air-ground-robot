#!/usr/bin/env python3
"""arm_steer_ab.py —— 摆臂角 A/B：满舵纯搓转的偏航率

为什么做这个实验
----------------
009 地面段（`run.py land`）实测转 77.6° 用了 16.0 s = **4.76 °/s**，
而《PX4地面驱动方案.md》§14.4 的实测表是 **34° 下 −34 °/s**，差 7 倍。

根因怀疑：007 链路只发了 `187 param7=2`（10 路档位 → 135°），
**从来没发 `187 param7=1`（9 路摆臂 → 34°）**。而 airframe 里
`SIM_GZ_SV_DIS1 = 0 → angle = 0°`，`model.sdf` 的 `servo_0`
`initial_position = 0`，所以地面段摆臂一直停在 0°（桨位）。

本脚本把**其它条件全部固定**，只改摆臂角，测同一指令下的偏航率：

    A  arm = 0°   （不发 187 param7=1，复现 009 现状）
    B  arm = 34°  （187 param7=1，param1 = 34/26 − 1 = 0.3077）

控制变量
--------
· 摆臂角之外不碰任何 GD_* 参数；显式把 GD_YAW_GAIN 写回 1.5、
  GD_TURN_SLOW 写回 1.0（009 里曾运行时改成 5.0，且 PX4 会把
  PARAM_SET 持久化进 parameters.bson —— 必须主动复位）
· 每段都是「先摆臂 → 等舵机到位 → 再打满舵 5 s」
· 时间基准用墙钟；psi 用 ATTITUDE.yaw 差分并解卷绕

判据（写死在下面，先定判据再测）
------------------------------
  · |Δψ_B| / |Δψ_A| ≥ 3        → 证实「摆臂没放下来」是主因
  · 两段位移都应 < 0.30 m      → 确认测的是原地搓转，不是画圈
  · B 的偏航率应落在 20~40 °/s → 与文档 §14.4 的 −34 °/s 同量级

用法
----
  python3 arm_steer_ab.py                 # 起 SITL，跑 A/B
  python3 arm_steer_ab.py --no-launch     # 复用已跑的 SITL
  python3 arm_steer_ab.py --arms 0,34,45  # 自定义角度列表
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "experiments", "002-ground-drive"))

from drive_controller import MavBackend, wrap_pi            # noqa: E402

# ── 与 airframe / module.yaml 对齐 ──
CMD_DO_SET_ACTUATOR = 187
ACT_ARM = 1          # param7=1 → 第 9 路：摆臂
ACT_MODE = 2         # param7=2 → 第 10 路：档位（45° 空中 / 135° 地面）
GD_YAW_GAIN = 1.5    # module.yaml 默认值（009 里曾运行时改成 5.0）
GD_TURN_SLOW = 1.0   # 满舵纵向归零 → 纯原地搓转
GD_MAX_SPEED = 1.2
PX4_MAIN_AUTO = 4
PX4_SUB_EXTERNAL1 = 11
MODE_GROUND_DRIVE = 0x0B040000

MEASURE_S = 5.0      # 每段测量时长
SAMPLE_HZ = 20.0
SERVO_WAIT_S = 3.0   # 摆臂到位等待（舵机 0.6 rad/s，52° 需 1.5 s，留余量）


def arm_cmd_value(deg: float) -> float:
    """摆臂角 → 187 param1。airframe: angle = 26 × (param1 + 1)"""
    return deg / 26.0 - 1.0


def say(msg: str) -> None:
    print(msg, flush=True)


# ─────────────────────────── SITL ───────────────────────────
def start_sitl(log_path: str, world: str | None = None):
    scripts = os.path.join(ROOT, "scripts")
    say("清理残留 PX4 / Gazebo …")
    subprocess.run(["bash", os.path.join(scripts, "stop.sh")],
                   capture_output=True, text=True)
    say(f"启动 SITL（日志 {log_path}）…")
    env = dict(os.environ)
    env.setdefault("HEADLESS", "1")
    if world:
        env["WORLD"] = world          # run_sitl.sh: WORLD="${WORLD:-airground}"
        say(f"  世界：{world}")
    lf = open(log_path, "w", encoding="utf-8")
    proc = subprocess.Popen(
        ["bash", os.path.join(scripts, "run_sitl.sh")],
        cwd=ROOT, stdout=lf, stderr=subprocess.STDOUT,
        start_new_session=True, env=env)
    return proc, lf


def stop_sitl(proc, lf):
    try:
        if proc and proc.poll() is None:
            subprocess.run(["bash",
                            os.path.join(ROOT, "scripts", "stop.sh")],
                           capture_output=True, text=True)
            proc.terminate()
    finally:
        try:
            lf.close()
        except Exception:                       # noqa: BLE001
            pass


# ─────────────────────── 进入地面模式 ───────────────────────
def enter_ground_drive(mav: MavBackend, arm_deg: float,
                       retries: int = 12) -> bool:
    """ARM → 摆臂 → 档位地面 → AUTO.EXTERNAL1

    ⚠️ 顺序不可换：187 在未解锁时会被 mixer 的 DIS 值覆盖，
       而先解锁再让 mux 进地面档，解锁瞬间才不会驱动螺旋桨。
    """
    mav.set_msg_interval(32, 50)     # LOCAL_POSITION_NED
    mav.set_msg_interval(30, 50)     # ATTITUDE
    # 摇杆必须先发起来：ground_drive 只认 manual_control_setpoint，
    # 且 updateModeSwitch() 靠 |aux2| ≥ 0.2 判定地面档
    mav.mc_fwd = 0.0
    mav.mc_steer = 0.0
    mav.mc_aux2 = 1.0
    mav.pump(0.5)

    ok = False
    for attempt in range(1, retries + 1):
        mav.cmd(400, 1.0)            # ARM
        mav.pump(1.0)
        if mav.armed:
            ok = True
            if attempt > 1:
                say(f"  解锁成功（第 {attempt} 次）")
            break
    if not ok:
        say("  ✘ 解锁失败")
        return False

    mav.cmd(187, arm_deg_value := arm_cmd_value(arm_deg),
            0, 0, 0, 0, 0, float(ACT_ARM))
    say(f"  摆臂 → {arm_deg:.0f}°（187 param1={arm_deg_value:+.3f}，param7={ACT_ARM}）")
    mav.pump(SERVO_WAIT_S)

    mav.cmd(187, 1.0, 0, 0, 0, 0, 0, float(ACT_MODE))   # 档位 → 135° 地面

    # ⚠️ 必须**轮询重试**切模式，不能"等固定时间再发一次"。
    #    ground_drive 的 arming gate 看的是**时间外推出来的档位角**
    #    （`GD_SERVO_RATE` 默认 40 °/s，45°→135° 要 2.25 s），而这里只等 1.8 s
    #    就会赶在门控放行之前发 176 → 被拒 → 卡在 AUTO.LOITER
    #    （实测 custom_mode=0x03040000）。
    #    2026-12-05：`start_gui.sh` 删掉 parameters.bson、回到纯默认参数后才暴露
    #    （此前 bson 里可能存了更快的 GD_SERVO_RATE）。
    good = False
    for k in range(1, 13):
        mav.cmd(176, 1.0, float(PX4_MAIN_AUTO), float(PX4_SUB_EXTERNAL1))
        mav.pump(0.7)
        if (mav.custom_mode or 0) == MODE_GROUND_DRIVE:
            good = True
            if k > 1:
                say(f"  切 GROUND_DRIVE 成功（第 {k} 次，共等 {k * 0.7:.1f} s）")
            break

    mode = mav.custom_mode or 0
    say(f"  armed={mav.armed}  custom_mode=0x{mode:08x}"
        + ("" if good else f"  ⚠️ 期望 0x{MODE_GROUND_DRIVE:08x}"))
    return good


# ─────────────────────── 单段测量 ───────────────────────
def measure_turn(mav: MavBackend, steer: float = +1.0,
                 secs: float = MEASURE_S) -> dict:
    """满舵 secs 秒，返回 Δψ / 偏航率 / 位移"""
    mav.mc_fwd = 0.0
    mav.mc_steer = 0.0
    mav.pump(1.2)                     # 静止基线

    n0, e0, psi0 = mav.pose()
    t0 = time.time()
    psi_prev = psi0
    unwrapped = 0.0
    samples = []
    while time.time() - t0 < secs:
        mav.mc_steer = steer
        mav.poll()
        dp = wrap_pi(mav.psi - psi_prev)
        unwrapped += dp
        psi_prev = mav.psi
        samples.append((time.time() - t0, math.degrees(unwrapped),
                        math.degrees(mav.psi)))
        time.sleep(1.0 / SAMPLE_HZ)

    mav.mc_steer = 0.0
    mav.pump(0.6)
    n1, e1, _ = mav.pose()
    dt = time.time() - t0
    dpsi = math.degrees(unwrapped)
    return {
        "dpsi_deg": dpsi,
        "rate_dps": dpsi / max(dt, 1e-6),
        "dt_s": dt,
        "disp_m": math.hypot(n1 - n0, e1 - e0),
        "psi0_deg": math.degrees(psi0),
        "samples": samples,
    }


# ─────────────────────────── 主流程 ───────────────────────────
def main() -> int:
    ap = argparse.ArgumentParser(description="摆臂角 → 转向能力 A/B")
    ap.add_argument("--arms", default="0,34",
                    help="摆臂角列表，逗号分隔（默认 0,34）")
    ap.add_argument("--no-launch", action="store_true",
                    help="复用已在跑的 SITL")
    ap.add_argument("--port", type=int, default=18570)
    ap.add_argument("--local", type=int, default=14621)
    ap.add_argument("--secs", type=float, default=MEASURE_S)
    ap.add_argument("--steer", type=float, default=1.0,
                    help="摇杆横向 [-1,1]（符号不影响 |Δψ|）")
    ap.add_argument("--out", default=os.path.join(HERE, "arm_steer_ab.json"))
    args = ap.parse_args()

    arms = [float(s) for s in args.arms.split(",") if s.strip()]
    log_path = os.path.join("/tmp", "sitl_arm_ab.log")

    proc = lf = None
    if not args.no_launch:
        proc, lf = start_sitl(log_path)

    rows = []
    try:
        mav = MavBackend(port=args.port, local=args.local)
        say(f"等待 SITL 就绪（@{args.port}）…")
        if not mav.wait_ready(timeout=90.0):
            say("✘ SITL 90 s 内未就绪")
            return 2
        say("✔ SITL 就绪")

        # 复位参数：009 曾在运行时把 GD_YAW_GAIN 改成 5.0，
        # 而 PARAM_SET 会被 PX4 持久化进 parameters.bson
        mav.set_param("GD_YAW_GAIN", GD_YAW_GAIN)
        mav.set_param("GD_TURN_SLOW", GD_TURN_SLOW)
        mav.set_param("GD_MAX_SPEED", GD_MAX_SPEED)
        mav.pump(1.0)
        say(f"参数复位：GD_YAW_GAIN={GD_YAW_GAIN}  "
            f"GD_TURN_SLOW={GD_TURN_SLOW}  GD_MAX_SPEED={GD_MAX_SPEED}")

        first = True
        for deg in arms:
            say(f"\n{'=' * 66}\n摆臂 {deg:.0f}°\n{'=' * 66}")
            if first:
                if not enter_ground_drive(mav, deg):
                    say("✘ 无法进入 GROUND_DRIVE")
                    return 3
                first = False
            else:
                # 只在原地改摆臂角，不动模式
                mav.cmd(187, arm_cmd_value(deg), 0, 0, 0, 0, 0, float(ACT_ARM))
                say(f"  摆臂 → {deg:.0f}°（187 param1={arm_cmd_value(deg):+.3f}）")
                mav.pump(SERVO_WAIT_S)

            r = measure_turn(mav, steer=args.steer, secs=args.secs)
            r["arm_deg"] = deg
            rows.append(r)
            say(f"  Δψ = {r['dpsi_deg']:+8.1f}°   "
                f"偏航率 = {r['rate_dps']:+7.2f} °/s   "
                f"位移 = {r['disp_m']:.3f} m   ({r['dt_s']:.1f} s)")

    finally:
        try:
            mav.cmd(400, 0.0)            # DISARM
            mav.pump(1.5)
        except Exception:                # noqa: BLE001
            pass
        if not args.no_launch:
            stop_sitl(proc, lf)

    # ── 汇总 ──
    say(f"\n{'=' * 66}\n汇总\n{'=' * 66}")
    say(f"  {'摆臂':>6}  {'Δψ °':>9}  {'偏航率 °/s':>11}  {'位移 m':>8}")
    for r in rows:
        say(f"  {r['arm_deg']:5.0f}°  {r['dpsi_deg']:+9.1f}  "
            f"{r['rate_dps']:+11.2f}  {r['disp_m']:8.3f}")

    verdict = []
    if len(rows) >= 2:
        a, b = rows[0], rows[-1]
        ratio = abs(b["rate_dps"]) / max(abs(a["rate_dps"]), 1e-6)
        verdict.append(f"判据① |Δψ_B|/|Δψ_A| = {ratio:.2f}（要求 ≥ 3）"
                       f"{'  ✅' if ratio >= 3 else '  ❌'}")
        verdict.append(f"判据② 两段位移 max = "
                       f"{max(a['disp_m'], b['disp_m']):.3f} m（要求 < 0.30）"
                       f"{'  ✅' if max(a['disp_m'], b['disp_m']) < 0.30 else '  ❌'}")
        verdict.append(f"判据③ B 偏航率 {b['rate_dps']:+.1f} °/s 落在 20~40"
                       f"{'  ✅' if 20 <= abs(b['rate_dps']) <= 40 else '  ❌'}")
    for v in verdict:
        say("  " + v)

    with open(args.out, "w", encoding="utf-8") as f:
        json.dump({"rows": rows, "verdict": verdict, "args": vars(args)},
                  f, ensure_ascii=False, indent=2)
    say(f"\n结果写入 {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
