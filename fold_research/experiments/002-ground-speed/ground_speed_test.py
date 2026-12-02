#!/usr/bin/env python3
"""
ground_speed_test.py —— EXT2 地面段速度闭环标定（不需要起飞）

目的
----
验证 airground_transition 的「地面跟车」通路：
    trajectory_setpoint.velocity  →  v_sp
    vehicle_local_position vx/vy  →  v_meas
    PI                            →  v_used
    运动学分配                     →  ctrl_a / ctrl_b

流程
----
  1. 等 SITL 就绪
  2. 发 187 param7=1 把摆臂放到地面工作角（默认 34°）——
     ⚠️ 这一步不能省：0° 时轮盘是【平面贴地】，驱动它只会打滑，
     实测会得到负速度（机构被拖着往反方向走）。
     映射：value = angle/26 − 1（MINA1=0° / MAXA1=52°）
  3. 发 187 param7=2（档位 → 地面 135°），等 mux 行程走完（1 s + 余量）
  4. 解锁 → 切 EXTERNAL1
     ⚠️ 顺序很重要：必须先让 mux 进地面模式再解锁，
        否则解锁瞬间 control_allocator 的输出会驱动螺旋桨。
  5. 以 20 Hz 持续发 SET_POSITION_TARGET_LOCAL_NED（只用速度位），
     速度台阶 0 → 0.3 → 0.6 → 0.9 → 0.6 → 0.3 → 0
     PX4 会把它们转成 trajectory_setpoint，模块从那里取 v_sp。
  6. 每 20 ms 记一次 LOCAL_POSITION_NED，算阶跃响应：
     上升时间(10→90%)、超调、稳态均值和稳态误差

判读
----
  PX4 控制台可随时 `airground_transition status` 看
      speed loop : src=ext  v_sp=+0.600  v_meas=+0.58x  i=...
  src 必须是 ext（不是 stick），否则说明 trajectory_setpoint 没进来。

用法
----
    python3 ground_speed_test.py [--steps 0.3,0.6,0.9,0.6,0.3] [--hold 6]
"""

import argparse
import math
import os
import re
import socket
import subprocess
import sys
import time

from pymavlink.dialects.v20 import common as mav_common

PORT = 18570
LOCAL = 14555          # 独立端口，避开 QGC(14550)/001 实验(14554)/yaw_test(14553)

PX4_CUSTOM_MAIN_AUTO = 4
PX4_CUSTOM_SUB_EXTERNAL1 = 11
PX4_CUSTOM_MAIN_POSCTL = 3

PARTITION = os.environ.get("GZ_PARTITION", "fold")


def gz_model_pos():
    """Gazebo 真值位置（ENU）。EKF 会跳变，量位移必须用真值。"""
    env = dict(os.environ, GZ_PARTITION=PARTITION)
    out = subprocess.run(["gz", "topic", "-e", "-t", "/world/airground/pose/info", "-n", "1"],
                         capture_output=True, text=True, timeout=15, env=env).stdout
    for blk in out.split("pose {")[1:]:
        m = re.search(r'name:\s*"([^"]+)"', blk)
        if m and m.group(1).startswith("airground"):
            p = re.search(r"position\s*\{(.*?)\}", blk, re.S)
            if p:
                s = p.group(1)
                xs = re.search(r"x:\s*(-?[\d.eE+\-]+)", s)
                ys = re.search(r"y:\s*(-?[\d.eE+\-]+)", s)
                if xs and ys:
                    return (float(xs.group(1)), float(ys.group(1)))
    return None


class Link:
    def __init__(self):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.s.bind(("127.0.0.1", LOCAL))
        self.s.setblocking(False)
        self.mav = mav_common.MAVLink(None, srcSystem=255, srcComponent=0)
        self.mav.robust_parsing = True
        self.armed = None
        self.custom_mode = None
        self.x = self.y = self.z = float("nan")
        self.vn = self.ve = self.vd = float("nan")
        self.yaw = 0.0
        self.t0 = time.time()

    # ---------- 发送 ----------
    def send(self, msg):
        try:
            self.s.sendto(msg.pack(self.mav), ("127.0.0.1", PORT))
        except OSError:
            pass

    def cmd(self, c, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
        self.send(mav_common.MAVLink_command_long_message(
            1, 1, c, 0, p1, p2, p3, p4, p5, p6, p7))

    def set_vel(self, vn, ve, vd=0.0, yaw=0.0):
        boot_ms = int((time.time() - self.t0) * 1000) % (2 ** 32)
        # type_mask = 7(忽略位置) | 2048(忽略 yaw rate)
        self.send(mav_common.MAVLink_set_position_target_local_ned_message(
            boot_ms, 1, 1, mav_common.MAV_FRAME_LOCAL_NED, 7 | 2048,
            0.0, 0.0, 0.0, vn, ve, vd, 0.0, 0.0, 0.0, yaw, 0.0))

    # ---------- 接收 ----------
    def drain(self):
        while True:
            try:
                data, _ = self.s.recvfrom(65535)
            except (BlockingIOError, OSError):
                return
            for m in self.mav.parse_buffer(data) or []:
                t = m.get_type()
                if t == "HEARTBEAT" and m.get_srcSystem() != 255:
                    self.armed = bool(m.base_mode & 128)
                    self.custom_mode = m.custom_mode
                elif t == "LOCAL_POSITION_NED":
                    self.x, self.y, self.z = m.x, m.y, m.z
                    self.vn, self.ve, self.vd = m.vx, m.vy, m.vz
                elif t == "ATTITUDE":
                    self.yaw = m.yaw

    def pump(self, secs, speed=None, hb=True):
        """speed != None 时按当前航向发前向速度目标"""
        t_end = time.time() + secs
        while time.time() < t_end:
            if hb:
                self.send(mav_common.MAVLink_heartbeat_message(6, 8, 0, 0, 0, 3))
            if speed is not None:
                self.set_vel(speed * math.cos(self.yaw), speed * math.sin(self.yaw))
            self.drain()
            time.sleep(0.02)

    def speed_meas(self):
        return self.vn * math.cos(self.yaw) + self.ve * math.sin(self.yaw)


def analyse(samples, target):
    """samples: [(t, v)]，只取到位后的稳态段与阶跃段"""
    if not samples:
        return None

    vmax = max(v for _, v in samples)
    vmin = min(v for _, v in samples)
    # 稳态：取后 1/4 段平均。
    # ⚠️ 以前只取最后 10 帧（0.2 s），速度稍有波动读数就完全失真，
    #    出现过“指令 1.2 读到 0.056、下一级却到 1.619”这种自相矛盾的结果。
    n = max(1, len(samples) // 4)
    tail = samples[-n:]
    final = sum(v for _, v in tail) / len(tail)

    # 上升时间：从 10% 到 90%（按幅值方向）
    lo, hi = 0.1 * target, 0.9 * target
    t10 = t90 = None
    for t, v in samples:
        if t10 is None and v >= lo:
            t10 = t
        if t10 is not None and t90 is None and v >= hi:
            t90 = t
            break

    rise = (t90 - t10) if (t10 is not None and t90 is not None) else float("nan")
    over = (vmax - target) / target * 100.0 if target > 0 else 0.0
    return dict(final=final, err=final - target, rise=rise, over=over, vmax=vmax, vmin=vmin)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", default="0.3,0.6,0.9,0.6,0.3",
                    help="速度台阶序列 (m/s)，逗号分隔")
    ap.add_argument("--hold", type=float, default=6.0, help="每级保持秒数")
    ap.add_argument("--gear-wait", type=float, default=1.8,
                    help="发 187 后等档位行程的秒数（mux mode_travel_s=1.0）")
    ap.add_argument("--arm-deg", type=float, default=34.0,
                    help="地面工作摆臂角（度）。0° 时轮盘平面贴地，跑不动")
    ap.add_argument("--trace", type=float, default=0.0,
                    help=">0 时只跑一级该速度值，并每 0.2 s 打印一行时程")
    ap.add_argument("--trace-sec", type=float, default=8.0)
    args = ap.parse_args()

    steps = [float(s) for s in args.steps.split(",") if s.strip()]
    link = Link()
    results = []

    try:
        # ⓪ 等 SITL 就绪
        t_wait = time.time()
        while time.time() - t_wait < 40.0:
            link.pump(0.2)
            if abs(link.z) < 1.0 and link.armed is not None:
                break
        else:
            print("SITL 40 s 内未就绪，退出。")
            return 1

        link.pump(0.5)
        print(f"就绪：z={link.z:.3f}  yaw={math.degrees(link.yaw):.1f}°")

        # ① 先解锁：187 在【未解锁】时是无效的（mixer 走 DIS 值），
        #    所以必须先 arm，再让摆臂/档位动，否则前几级台阶都是在
        #    摆臂还在转、档位还没啮合的时候测的。
        link.cmd(400, 1.0)
        link.pump(0.6)
        print(f"armed = {link.armed}")

        arm_val = args.arm_deg / 26.0 - 1.0
        link.cmd(187, arm_val, 0, 0, 0, 0, 0, 1.0)
        print(f"发 187 param7=1（摆臂 → {args.arm_deg:.0f}°，value={arm_val:+.3f}），"
              f"等 3.5 s…")
        link.pump(3.5)

        # ② 档位 → 地面，等行程走完
        link.cmd(187, 1.0, 0, 0, 0, 0, 0, 2.0)
        print(f"发 187 param7=2（档位→地面），等 {args.gear_wait:.1f} s 行程…")
        link.pump(args.gear_wait)

        # ③ 切 EXTERNAL1

        link.cmd(176, 1.0, PX4_CUSTOM_MAIN_AUTO, float(PX4_CUSTOM_SUB_EXTERNAL1))
        link.pump(0.4)
        print(f"custom_mode = 0x{link.custom_mode:08x}  (期望 0x0b040000)")

        # ④ 速度台阶
        if args.trace > 0.0:
            print(f"\n=== 时程追踪：{args.trace:.2f} m/s，{args.trace_sec:.0f} s ===")
            print(f"{'t':>6} {'v_meas':>8} {'yaw°':>8} {'x':>8} {'y':>8}")
            t_start = time.time()
            next_print = 0.0

            while time.time() - t_start < args.trace_sec:
                link.pump(0.02, args.trace)
                t = time.time() - t_start

                if t >= next_print:
                    print(f"{t:6.2f} {link.speed_meas():+8.3f} {math.degrees(link.yaw):8.1f} "
                          f"{link.x:+8.3f} {link.y:+8.3f}")
                    next_print += 0.2

            link.pump(1.5, 0.0)
            return 0

        print("\n=== 速度台阶 ===")
        for target in steps:
            samples = []
            p0 = (link.x, link.y)
            g0 = gz_model_pos()
            t_start = time.time()

            while time.time() - t_start < args.hold:
                link.pump(0.02, target)
                samples.append((time.time() - t_start, link.speed_meas()))

            dt = time.time() - t_start
            dist = math.hypot(link.x - p0[0], link.y - p0[1])
            g1 = gz_model_pos()
            gz_dist = (math.hypot(g1[0] - g0[0], g1[1] - g0[1])
                       if (g0 and g1) else float("nan"))
            v_path = dist / dt          # EKF 位移（会被跳变污染）
            v_true = gz_dist / dt       # Gazebo 真值

            r = analyse(samples, target)
            results.append((target, r, v_path, v_true))

            print(f"  {target:.2f} m/s → 真值 {v_true:+.3f}（误差 {v_true - target:+.3f}）"
                  f"  EKF位移 {v_path:+.3f}  投影 {r['final']:+.3f}"
                  f"  真位移 {gz_dist:5.2f} m")

        # ⑤ 归零
        link.pump(1.5, 0.0)

    finally:
        link.cmd(400, 0.0)
        link.pump(0.8)

    # ⑥ 汇总
    print("\n=== 汇总（以 Gazebo 真值为准）===")
    print(f"{'目标':>6} {'真值速度':>9} {'误差':>8} {'误差%':>8} {'EKF位移':>9} {'投影':>8}")
    total_err = 0.0
    n = 0
    for target, r, v_path, v_true in results:
        pct = 100.0 * (v_true - target) / target if target else 0.0
        total_err += abs(pct)
        n += 1
        print(f"{target:6.2f} {v_true:9.3f} {v_true - target:+8.3f} {pct:+8.1f} "
              f"{v_path:9.3f} {r['final']:8.3f}")
    if n:
        print(f"\n平均绝对误差：{total_err / n:.1f}%")

    print("\n提示：PX4 控制台 `airground_transition status` 里 speed loop 的 "
          "src 应为 ext，v_meas 应跟随 v_sp。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
