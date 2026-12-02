#!/usr/bin/env python3
"""
verify_boost.py —— 验证 GD_TURN_BOOST（转向伴速）是否真的解决「静止转不动」

背景（2026-10-18 日志 12_32_54.ulg 实测）
----------------------------------------
四轮滑移转向原地搓转的力矩比是纯几何量：
    驱动 = 2·mu·N·(W/2)，擦阻 = 4·mu·N·r，r = 0.1335
    比值 = 0.618 < 1   （mu 被约掉，调增益/力矩都没用）
⇒ 静止时转不动；只有纵向滚动能撬开静摩擦。

但纵向滚动只在「启动」有用，长期带着会挤占摩擦圆。
所以 GD_TURN_BOOST 做成带陀螺反馈的自适应托底：
    |roll| ≥ GD_TURN_STICK 且 |wz| < 0.08 → 介入
    |wz| > 0.18                          → 退出

本脚本要回答三个问题
--------------------
Q1  静止 + 纯打方向：GD_TURN_BOOST=0 时是不是真的纹丝不动？
Q2  同样输入，GD_TURN_BOOST=0.45 时能不能转起来？转多少度？
Q3  满油门转弯时，伴速会不会反而拖慢/干扰？

用法
----
  python3 verify_boost.py                # 全跑
  python3 verify_boost.py --only A       # 只跑某组
"""

import argparse
import math
import time

from verify_reversible import Link, SERVO_GROUND

# 与本项目 module.yaml 一致
PARAM_BOOST = "GD_TURN_BOOST"
PARAM_STICK = "GD_TURN_STICK"

# MAV_PARAM_TYPE_REAL32
_MAV_PARAM_TYPE_REAL32 = 9


def set_param(link, name, value, settle=1.2):
    """设浮点参数。PX4 对类型不匹配会静默丢弃，所以显式给 REAL32。"""
    from pymavlink.dialects.v20 import common as mav_common

    buf = name.encode() if isinstance(name, str) else name
    link._send(mav_common.MAVLink_param_set_message(
        1, 1, buf, float(value), _MAV_PARAM_TYPE_REAL32))
    link.hold(settle)


def measure(link, title, throttle, steer, secs, settle=1.2):
    """设定摇杆 → 稳定 → 测一段。返回 dict。"""
    from verify_steer import gz_state, gz_motors, wrap

    link.throttle = throttle
    link.steer = steer
    link.hold(settle)                       # pump 在跑，指令生效

    s0 = gz_state()
    m = gz_motors()

    link.hold(secs)                         # ⚠️ 不能 time.sleep：会断 MANUAL_CONTROL

    s1 = gz_state()

    if s0 is None or s1 is None or s0[4] is None or s1[4] is None:
        print(f"  {title:<34} 位姿读取失败")
        return None

    dt = s1[4] - s0[4]
    dx, dy = s1[0] - s0[0], s1[1] - s0[1]
    dist = (dx * dx + dy * dy) ** 0.5
    dyaw = wrap(s1[3] - s0[3])

    yaw0 = s0[3]
    lon = dx * math.cos(yaw0) + dy * math.sin(yaw0)
    rate = dyaw / dt if dt > 0 else 0.0

    r = dict(title=title, dt=dt, dist=dist, lon=lon,
             dyaw=dyaw * 57.2957795, rate=rate * 57.2957795, motors=m)

    mm = "?" if not m else "[" + ",".join(f"{v:.0f}" for v in m) + "]"
    print(f"  {title:<34} Δt={dt:4.1f}s 位移={dist:5.3f}m 纵={lon:+6.3f}m "
          f"Δyaw={r['dyaw']:+7.1f}° ({r['rate']:+6.1f}°/s) 电机={mm}")
    return r


def stop(link, secs=2.5):
    link.throttle = 0.0
    link.steer = 0.0
    link.hold(secs)


def setup(link):
    link.servo = SERVO_GROUND
    link.arm(False, force=True)
    link.hold(2.0)
    link.hold(3.0)
    link.keep_mode = True
    link.set_mode()
    link.t_mode = time.time()
    link.hold(6.0)
    link.arm(True)
    link.wait_armed(True, timeout=20.0)


# ─────────────────────────── 各组 ───────────────────────────
def group_A(link):
    """Q1/Q2：静止 + 纯打方向 —— 伴速开 / 关 对照"""
    print("\n【A】静止 + 纯打方向 roll=+1.0, throttle=0（最能暴露 stick-slip 的场景）")
    print("    判据：boost=0 应几乎不转（|Δyaw|<10°）；boost=0.45 应转起来")

    set_param(link, PARAM_BOOST, 0.0)
    stop(link, 2.0)
    a_off = measure(link, "A1 roll+1.0  boost=0.00（关闭）", 0.0, +1.0, 4.0)
    stop(link, 3.0)

    set_param(link, PARAM_BOOST, 0.45)
    stop(link, 2.0)
    a_on = measure(link, "A2 roll+1.0  boost=0.45（开启）", 0.0, +1.0, 4.0)
    stop(link, 3.0)

    if a_off and a_on:
        print("\n    ⇒ ", end="")
        gain = abs(a_on["dyaw"]) / max(abs(a_off["dyaw"]), 1e-3)
        print(f"关闭 {a_off['dyaw']:+.1f}° → 开启 {a_on['dyaw']:+.1f}°，"
              f"提升 {gain:.1f}×")
        if abs(a_on["dyaw"]) < 10.0:
            print("       🔴 开启后仍几乎不转 —— 伴速没生效，先看 `ground_drive status` 的 turn boost 行")
        elif abs(a_off["dyaw"]) < 10.0 <= abs(a_on["dyaw"]):
            print("       ✅ 符合预期：关闭时卡死，开启后能转")
        else:
            print("       ⚠️ 关闭时也能转（说明这次没踩到静摩擦死锁），对比不足以定论，需重复")
    return a_off, a_on


def group_B(link):
    """复现日志段 8：边倒车边打满方向"""
    print("\n【B】倒车 + 满打方向 throttle=-0.24, roll=+1.0（复现日志 t=126 s 的失败场景）")
    print("    日记里这一段差速 +0.165 却 ωz=0.000，完全不动")

    set_param(link, PARAM_BOOST, 0.0)
    stop(link, 2.0)
    b_off = measure(link, "B1 倒车+满舵  boost=0.00", -0.24, +1.0, 4.0)
    stop(link, 3.0)

    set_param(link, PARAM_BOOST, 0.45)
    stop(link, 2.0)
    b_on = measure(link, "B2 倒车+满舵  boost=0.45", -0.24, +1.0, 4.0)
    stop(link, 3.0)

    if b_off and b_on:
        print(f"\n    ⇒ 关闭 {b_off['dyaw']:+.1f}° → 开启 {b_on['dyaw']:+.1f}°")
    return b_off, b_on


def group_C(link):
    """Q3：满油门转弯，确认伴速不拖慢"""
    print("\n【C】满油门 + 满打方向 throttle=+1.0, roll=+1.0")
    print("    判据：伴速是「下限」不是「限速」，两组的 Δyaw 和位移都应接近")

    set_param(link, PARAM_BOOST, 0.0)
    stop(link, 2.0)
    c_off = measure(link, "C1 满油门+满舵 boost=0.00", +1.0, +1.0, 4.0)
    stop(link, 3.0)

    set_param(link, PARAM_BOOST, 0.45)
    stop(link, 2.0)
    c_on = measure(link, "C2 满油门+满舵 boost=0.45", +1.0, +1.0, 4.0)
    stop(link, 3.0)

    if c_off and c_on:
        dd = abs(c_on["dist"] - c_off["dist"])
        print(f"\n    ⇒ 位移差 {dd:.3f} m，Δyaw 差 {c_on['dyaw'] - c_off['dyaw']:+.1f}°"
              f"  {'✅ 无干扰' if dd < 0.4 else '⚠️ 有干扰，需检查'}")
    return c_off, c_on


GROUPS = {"A": group_A, "B": group_B, "C": group_C}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", default="", help="A,B,C 的子集，默认全跑")
    args = ap.parse_args()

    only = [g.strip().upper() for g in args.only.split(",") if g.strip()] or list(GROUPS)

    link = Link()
    print("=" * 78)
    print("verify_boost.py —— GD_TURN_BOOST 转向伴速验证")
    print("=" * 78)

    setup(link)
    results = {}

    try:
        for g in only:
            if g in GROUPS:
                results[g] = GROUPS[g](link)
    finally:
        # 收尾：恢复默认伴速，停车
        try:
            set_param(link, PARAM_BOOST, 0.45, settle=0.5)
            stop(link, 1.5)
        except Exception:
            pass

    print("\n" + "=" * 78)
    print("汇总")
    print("=" * 78)
    for g, v in results.items():
        if isinstance(v, tuple) and len(v) == 2 and v[0] and v[1]:
            print(f"  {g}: 关闭 {v[0]['dyaw']:+7.1f}°  →  开启 {v[1]['dyaw']:+7.1f}°")
    print("\n⚠️ 提示：仿真里 DART 的四圆柱接触会放大 stick-slip，")
    print("   0.618 这个比值本身与 mu 无关，真机上的绝对角度会更接近理论值。")


if __name__ == "__main__":
    main()
