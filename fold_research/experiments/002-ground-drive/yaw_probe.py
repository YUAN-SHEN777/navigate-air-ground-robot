#!/usr/bin/env python3
"""yaw_probe.py —— 一锤定音：转指令的符号与增益到底对不对

同时记录四路航向：
    指令 w_true      （控制器算出来的期望偏航率，NED，正=顺时针）
    真值 psi         （Gazebo 位姿四元数 → NED）
    EKF psi          （PX4 LOCAL_POSITION_NED + ATTITUDE）
    里程计 psi       （四轮速积分）
并且用**仿真时间**（来自 joint_state 的时间戳）算增益，不用墙钟
—— 本机 RTF≈0.4，用墙钟会把增益算小 2.4 倍，很容易误判。

用法
    GZ_PARTITION=fold python3 yaw_probe.py
"""

import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import drive_controller as D                                    # noqa: E402

CASES = [
    ("原地左转 w=+0.50", 0.0, +0.50, 4.0),
    ("原地右转 w=-0.50", 0.0, -0.50, 4.0),
    ("原地左转 w=+0.50", 0.0, +0.50, 4.0),
    ("边走边右转 v=.3 w=-.25", 0.30, -0.25, 5.0),
]


def truth_ned():
    g = D.gz_pose_enu()
    return D.enu_to_ned(g) if g else (float("nan"),) * 3


def main():
    mav = D.MavBackend()
    print("进入地面模式…")
    D.enter_ground_mode(mav)
    odom = D.OdometryBackend(mav=mav, seed=mav.pose())
    odom.pump(1.0)
    print(f"里程计已积 {odom.n_samples} 帧\n")

    dc = D.DriveController(odom)
    print(f"{'用例':<22}{'仿真时长':>10}{'指令Δpsi':>11}{'真值Δpsi':>11}"
          f"{'里程计Δpsi':>12}{'EKFΔpsi':>10}{'里程计增益':>11}")
    print("-" * 90)

    for name, v, w, wall_dur in CASES:
        o0 = odom.pose()[2]
        e0 = mav.pose()[2]
        g0 = truth_ned()[2]
        ts0 = odom.t_last
        t0 = time.time()
        while time.time() - t0 < wall_dur:
            odom.poll()
            dc.send_vehicle(v, w)
            time.sleep(0.05)
        dc.stop()
        odom.pump(0.4)
        o1 = odom.pose()[2]
        e1 = mav.pose()[2]
        g1 = truth_ned()[2]
        ts1 = odom.t_last
        dts = (ts1 - ts0) if (ts0 and ts1) else float("nan")

        do = D.wrap_pi(o1 - o0)
        de = D.wrap_pi(e1 - e0)
        dg = D.wrap_pi(g1 - g0)
        expect = w * dts
        gain = do / expect if abs(expect) > 1e-4 else float("nan")
        print(f"{name:<22}{dts:9.2f} s{math.degrees(expect):>+10.1f}°"
              f"{math.degrees(dg):>+10.1f}°{math.degrees(do):>+11.1f}°"
              f"{math.degrees(de):>+9.1f}°{gain:>11.2f}")
        mav.pump(0.4)

    print("\n读法：")
    print("  仿真时长 = joint_state 时间戳走过的秒数（不是墙钟）")
    print("  指令Δpsi = w × 仿真时长，是「理应转过的角度」")
    print("  里程计增益 = 里程计Δpsi / 指令Δpsi")
    print("      ≈ 1  → 里程计的转向尺度正确，可以直接做闭环反馈")
    print("      < 0  → 符号反了；≈ 0.3 → 尺度差 3 倍；负号+小值 → 两者都有")

    odom.close()
    mav.cmd(400, 0.0)
    mav.pump(0.8)
    return 0


if __name__ == "__main__":
    sys.exit(main())
