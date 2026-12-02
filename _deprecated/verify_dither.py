#!/usr/bin/env python3
"""
verify_dither.py —— 纵向抖动破锁验证

当下的证据链
------------
1. 原地搓转的力矩比是纯几何量：(W/2)/r = 0.618 < 1，μ 被约掉。
2. 单次 steer 测试呈严格双稳态：同一指令 5 次里可能 2 次转 89°、3 次转 0.0°。
3. GD_TURN_BOOST（伴速）实测无效：40% vs 基准 20%，倒车/满油门 0%。
4. GD_YAW_GAIN 1.5→5.0 只把成功率从 20% 提到 40%，无法根治。

⇒ 问题不是「力矩不够」，而是「静摩擦把系统锁在零解上」。
   一旦撬开，转向本身又很好（-89.6° / 3.2 s）。所以需要的是**主动破锁**。

本脚本验证：给纵向速度叠一个 5 Hz 方波（±amp），让四个轮子反复换向，
每次换向都是一次冲击，可能把系统从零解踢出去。

对照
----
  D0  纯 pivot，不抖（基准，预期 ~20%）
  D1  ±0.20 抖动
  D2  ±0.35 抖动

判据
----
成功率（|Δyaw| > 10° / 4 s）。能到 80% 以上才值得写进 C++。
"""

import argparse
import statistics
import time

from pymavlink.dialects.v20 import common as mav_common

from verify_reversible import Link
from verify_boost import set_param, stop, setup, PARAM_BOOST
from verify_steer import gz_state, gz_motors, wrap

HZ_PUMP = 30
HZ_DITHER = 5
SECS = 4.0


def _send_mc(link, pitch, roll, throttle):
    """立即发一条 MANUAL_CONTROL（绕过 pump 的 10 Hz 节流，用于抖动）"""
    link._send(mav_common.MAVLink_manual_control_message(
        1,
        int(round(500 + 500 * pitch)),
        int(round(1000 * roll)),
        int(round(500 + 500 * throttle)),
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0))


def hold_dither(link, secs, amp, hz):
    """边 pump 边抖：throttle 在 ±amp 之间以 hz 方波切换"""
    end = time.time() + secs
    period = 1.0 / HZ_PUMP
    i = 0

    while time.time() < end:
        if amp > 0:
            t = amp if (int(time.time() * hz) % 2 == 0) else -amp
        else:
            t = 0.0

        link.throttle = t
        link.pump()
        _send_mc(link, 0.0, link.steer, t)
        i += 1
        time.sleep(period)


def measure(link, title, steer, amp, secs=SECS, settle=1.0):
    link.throttle = 0.0
    link.steer = steer
    link.hold(settle)

    s0 = gz_state()
    m = gz_motors()

    hold_dither(link, secs, amp, HZ_DITHER)   # amp=0 → 纯 pivot

    s1 = gz_state()

    if s0 is None or s1 is None or s0[4] is None or s1[4] is None:
        print(f"  {title:<26} 位姿读取失败")
        return None

    dt = s1[4] - s0[4]
    dx, dy = s1[0] - s0[0], s1[1] - s0[1]
    dist = (dx * dx + dy * dy) ** 0.5
    dyaw = wrap(s1[3] - s0[3]) * 57.2957795

    print(f"  {title:<26} Δt={dt:4.1f}s Δyaw={dyaw:+7.1f}° 位移={dist:5.3f}m")
    return dyaw


def run_case(link, name, amp, n):
    print(f"\n{'=' * 74}\n{name}   (纯 pivot, roll=+1.0, 纵向抖动 ±{amp:.2f} @ {HZ_DITHER}Hz, ×{n})\n{'=' * 74}")
    vals = []

    for i in range(n):
        v = measure(link, f"{name} #{i + 1}", +1.0, amp)
        stop(link, 2.5)

        if v is not None:
            vals.append(v)

    if not vals:
        return None

    a = [abs(v) for v in vals]
    ok = sum(1 for v in a if v > 10)
    print(f"\n  |Δyaw| 中位={statistics.median(a):5.1f}° 最小={min(a):5.1f}° "
          f"最大={max(a):5.1f}°  成功率={ok}/{len(a)} ({100 * ok / len(a):.0f}%)")
    return vals


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-n", type=int, default=5)
    args = ap.parse_args()

    link = Link()
    print("=" * 74)
    print("verify_dither.py —— 纵向抖动破锁验证")
    print("=" * 74)

    setup(link)
    set_param(link, PARAM_BOOST, 0.0)     # 关掉伴速，避免混淆

    out = {}

    try:
        out["D0"] = run_case(link, "D0 不抖（基准）", 0.00, args.n)
        out["D1"] = run_case(link, "D1 抖 ±0.20", 0.20, args.n)
        out["D2"] = run_case(link, "D2 抖 ±0.35", 0.35, args.n)
    finally:
        try:
            link.throttle = 0.0
            link.steer = 0.0
            stop(link, 1.5)
        except Exception:
            pass

    print("\n" + "=" * 74)
    print("抖动破锁结果")
    print("=" * 74)
    for k, v in out.items():
        if v:
            a = [abs(x) for x in v]
            ok = sum(1 for x in a if x > 10)
            print(f"  {k}: min={min(a):6.1f}°  median={statistics.median(a):6.1f}°  成功={ok}/{len(a)}")


if __name__ == "__main__":
    main()
