#!/usr/bin/env python3
"""
smoke_test.py —— 改动后的快速冒烟验证（约 40 s）

覆盖本轮 7 项修改里可在线验证的 4 项：
  1. GD_TURN_BOOST / GD_TURN_STICK 已从参数表消失（未删干净会在此报出）
  2. GD_TURN_SLOW = 1.0 → 满舵时 v_cmd 归零（电机应回到 500±0.0825*500）
  3. fwd 饱和求和 → 直线 thr=0.5 应给出 0.6 m/s（1.2*0.5），ctrl=0.4
  4. 外推器/status 正常工作（不崩、不刷错误日志）

用法：先起仿真，再 `python3 smoke_test.py`
"""

import time

from verify_reversible import Link
from verify_boost import set_param, stop, setup
from verify_steer import gz_motors

RESET = "GD_TURN_BOOST"


def motor_to_ctrl(m):
    """电机输出 [0,1000] → 归一化 ctrl（500 = 停）"""
    return [round((v - 500.0) / 500.0, 3) for v in m]


def main():
    link = Link()
    print("=" * 70)
    print("smoke_test.py")
    print("=" * 70)

    setup(link)

    # ── 1. 已删除的参数不应再存在 ──
    print("\n[1] 参数清理")
    for name in ("GD_TURN_BOOST", "GD_TURN_STICK"):
        set_param(link, name, 0.5, settle=0.6)
    print("     已向 PX4 发送两个已删除参数（若仍存在会生效；看下面 status 是否有报错）")

    # ── 2. 直线 thr=0.5 ──
    print("\n[2] 直线 thr=0.5, steer=0（期望 ctrl=+0.400 → 电机 700）")
    link.throttle = 0.5
    link.steer = 0.0
    link.hold(2.0)
    m = gz_motors()
    print(f"     电机={m}  ctrl={motor_to_ctrl(m) if m else '?'}")
    stop(link, 2.0)

    # ── 3. 满舵 thr=1.0（TURN_SLOW=1.0 → v_cmd=0 → 纯 pivot）──
    print("\n[3] 满舵 thr=1.0（TURN_SLOW=1.0 ⇒ v_cmd 应被清零，只剩差速）")
    link.throttle = 1.0
    link.steer = 1.0
    link.hold(2.0)
    m = gz_motors()
    print(f"     电机={m}  ctrl={motor_to_ctrl(m) if m else '?'}")
    print("     期望 ≈ [459,541,459,541]（±0.0825，纯原地搓转，不含纵向分量）")
    stop(link, 2.0)

    # ── 4. 半舵 thr=1.0（TURN_SLOW=1.0 → v_cmd 减半 → 0.6 m/s）──
    print("\n[4] 半舵 thr=1.0, steer=0.5（v_cmd 应为 1.2*1*(1-0.5)=0.6 m/s）")
    link.throttle = 1.0
    link.steer = 0.5
    link.hold(2.0)
    m = gz_motors()
    print(f"     电机={m}  ctrl={motor_to_ctrl(m) if m else '?'}")
    print("     期望均值 ctrl ≈ 0.400（0.6 m/s × 0.6667）")
    stop(link, 2.0)

    print("\n完成。请同时检查 `ground_drive status` 的 calib 两行是否有输出。")


if __name__ == "__main__":
    main()
