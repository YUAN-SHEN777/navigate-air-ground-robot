#!/usr/bin/env python3
"""
verify_pivot.py —— 验证「转向时 v_cmd 强制归零」（GD_TURN_SLOW = 1.0）

改动
----
GD_TURN_SLOW 上限从 0.9 放开到 1.0，默认值改为 1.0：

    v_cmd = GD_MAX_SPEED * fwd * (1 - GD_TURN_SLOW * |roll|)
          = 1.2 * fwd * (1 - |roll|)        ← 满舵时精确为 0

即：只要打满舵，纵向指令归零，退化为纯原地搓转。

为什么值得单独测
----------------
之前只测过「静止起步纯 pivot」（2/10）和「带伴速」（2/10）。
但这次改动还带来一个新效应：**从运动中打满舵，差速指令会阶跃**。

例：thr=1.0 直行 → 满舵收油
    直行 ctrl = [+0.800, +0.800]
    满舵 ctrl = [-0.083, +0.083]
    ⇒ ctrl_a 跳变 -0.883，ctrl_b 跳变 -0.717

而日志 12_32_54.ulg 里 9 次「开始转」的瞬间，前 1.5 s 都有这种
差速突变（0.07~0.33）或 fwd 突变（0.27~0.78）。
所以「借动量 + 阶跃」可能比「从静止直接搓」更容易破锁。

对照
----
  W0  静止直接满舵（thr=0 全程，TURN_SLOW 不起作用）
  W1  预跑 thr=0.5 × 1.5 s → 满舵收油 3 s
  W2  预跑 thr=1.0 × 1.5 s → 满舵收油 3 s
  W3  W2 + GD_YAW_GAIN=3.0（纯 pivot 差速翻倍：±0.083 → ±0.165）

判据
----
|Δyaw| > 10° 记为成功；n=6 每组。
"""

import argparse
import statistics

from verify_reversible import Link
from verify_boost import set_param, stop, setup, PARAM_BOOST
from verify_steer import gz_state, gz_motors, wrap

PARAM_SLOW = "GD_TURN_SLOW"
PARAM_GAIN = "GD_YAW_GAIN"

TURN_SECS = 3.0


def _summary(vals):
    a = [abs(v) for v in vals]
    ok = sum(1 for x in a if x > 10)
    return (statistics.median(a), min(a), max(a), ok, len(a))


def measure_pivot(link, title, pre_thr, pre_secs, turn_secs=TURN_SECS):
    """先直线预跑 pre_secs，再满舵收油转 turn_secs"""
    # 每次测量前确保已解锁：land detector 偶尔会把轮子打滑误判成「起飞」，
    # 再被 COM_DISARM_LAND 当场上锁 → 后续全部无输出（实测踩过）
    link.arm(True)
    link.hold(0.3)

    if pre_secs > 0:
        link.throttle = pre_thr
        link.steer = 0.0
        link.hold(pre_secs)

    # 切换：满舵 + 收油（TURN_SLOW=1.0 ⇒ v_cmd 立即归零）
    link.throttle = 0.0
    link.steer = +1.0
    link.hold(0.15)

    s0 = gz_state()
    m = gz_motors()

    link.hold(turn_secs)

    s1 = gz_state()

    if s0 is None or s1 is None or s0[4] is None or s1[4] is None:
        print(f"  {title:<30} 位姿读取失败")
        return None

    dt = s1[4] - s0[4]
    dx, dy = s1[0] - s0[0], s1[1] - s0[1]
    dist = (dx * dx + dy * dy) ** 0.5
    dyaw = wrap(s1[3] - s0[3]) * 57.2957795

    mm = "?" if not m else "[" + ",".join(f"{v:.0f}" for v in m) + "]"
    print(f"  {title:<30} Δt={dt:4.1f}s Δyaw={dyaw:+7.1f}° 位移={dist:5.3f}m 电机={mm}")
    return dyaw


def run_case(link, tag, title, pre_thr, pre_secs, n, gain=None):
    print(f"\n{'=' * 74}\n{tag} {title}\n{'=' * 74}")

    if gain is not None:
        set_param(link, PARAM_GAIN, gain)
        print(f"  (GD_YAW_GAIN = {gain})")

    link.throttle = 0.0
    link.steer = 0.0
    link.hold(1.5)

    vals = []

    for i in range(n):
        v = measure_pivot(link, f"{tag} #{i + 1}", pre_thr, pre_secs)
        stop(link, 2.5)

        if v is not None:
            vals.append(v)

    if not vals:
        return None

    med, lo, hi, ok, tot = _summary(vals)
    print(f"\n  |Δyaw| 中位={med:5.1f}° 最小={lo:5.1f}° 最大={hi:5.1f}°  "
          f"成功率={ok}/{tot} ({100 * ok / tot:.0f}%)")
    return vals


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-n", type=int, default=6)
    ap.add_argument("--only", default="W0,W1,W2,W3")
    args = ap.parse_args()

    only = {s.strip().upper() for s in args.only.split(",") if s.strip()}

    link = Link()
    print("=" * 74)
    print(f"verify_pivot.py —— 转向时 v_cmd 归零（GD_TURN_SLOW=1.0）验证  组={sorted(only)}")
    print("=" * 74)

    setup(link)
    set_param(link, PARAM_BOOST, 0.0)          # 关掉伴速，只测归零
    set_param(link, PARAM_SLOW, 1.0)
    set_param(link, "COM_DISARM_LAND", 0.0)    # 运行时兑一下，防止旧固件没带上
    set_param(link, PARAM_GAIN, 1.5)

    out = {}

    try:
        if "W0" in only:
            out["W0"] = run_case(link, "W0", "静止直接满舵（基准）", 0.0, 0.0, args.n)

        if "W1" in only:
            out["W1"] = run_case(link, "W1", "预跑 thr=0.5 ×1.5s → 满舵收油", 0.5, 1.5, args.n)

        if "W2" in only:
            out["W2"] = run_case(link, "W2", "预跑 thr=1.0 ×1.5s → 满舵收油", 1.0, 1.5, args.n)

        if "W3" in only:
            out["W3"] = run_case(link, "W3", "W2 + GAIN=3.0（差速翻倍）", 1.0, 1.5, args.n, gain=3.0)
    finally:
        try:
            set_param(link, PARAM_GAIN, 1.5, settle=0.4)
            set_param(link, PARAM_SLOW, 1.0, settle=0.4)
            link.throttle = 0.0
            link.steer = 0.0
            stop(link, 1.5)
        except Exception:
            pass

    print("\n" + "=" * 74)
    print("汇总")
    print("=" * 74)
    for k, v in out.items():
        if v:
            med, lo, hi, ok, tot = _summary(v)
            print(f"  {k}: min={lo:6.1f}°  median={med:6.1f}°  成功={ok}/{tot}")


if __name__ == "__main__":
    main()
