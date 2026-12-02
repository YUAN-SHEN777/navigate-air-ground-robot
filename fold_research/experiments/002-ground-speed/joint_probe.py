#!/usr/bin/env python3
"""
joint_probe.py —— 诊断：档位（187 param7=2）到底切过去没有

判定逻辑
--------
  给一个电机指令后，看是谁在转：
    joint3..6  （桨）  在转  → mux 还在 AIR 模式，档位没生效
    joint7..10 （轮）  在转  → mux 已在地面模式，档位正常

  同时打印 servo_0（摆臂）角度，确认 187 param7=1 也生效。

做法
----
  同一进程内采样两次 /airground/joint_state（间隔 1 s），用角度差分算角速度。
  注意：joint_state 的 axis1.velocity 实测不被填充，只能靠差分。

用法
----
    GZ_PARTITION=fold python3 joint_probe.py
"""

import math
import os
import re
import socket
import subprocess
import sys
import time

import argparse

from pymavlink.dialects.v20 import common as mav_common

PORT = 18570
LOCAL = 14556
PARTITION = os.environ.get("GZ_PARTITION", "fold")

PX4_CUSTOM_MAIN_AUTO = 4
PX4_CUSTOM_SUB_EXTERNAL1 = 11

WHEELS = ["joint7", "joint8", "joint9", "joint10"]
PROPS = ["joint3", "joint4", "joint5", "joint6"]


class Link:
    def __init__(self):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.s.bind(("127.0.0.1", LOCAL))
        self.s.setblocking(False)
        self.mav = mav_common.MAVLink(None, srcSystem=255, srcComponent=0)
        self.mav.robust_parsing = True
        self.t0 = time.time()
        self.x = self.y = self.z = float("nan")
        self.vn = self.ve = float("nan")
        self.yaw = 0.0

    def send(self, msg):
        try:
            self.s.sendto(msg.pack(self.mav), ("127.0.0.1", PORT))
        except OSError:
            pass

    def cmd(self, c, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
        self.send(mav_common.MAVLink_command_long_message(
            1, 1, c, 0, p1, p2, p3, p4, p5, p6, p7))

    def set_vel(self, vn, ve):
        boot_ms = int((time.time() - self.t0) * 1000) % (2 ** 32)
        self.send(mav_common.MAVLink_set_position_target_local_ned_message(
            boot_ms, 1, 1, mav_common.MAV_FRAME_LOCAL_NED, 7 | 2048,
            0.0, 0.0, 0.0, vn, ve, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))

    def pump(self, secs, speed=None):
        t_end = time.time() + secs
        while time.time() < t_end:
            self.send(mav_common.MAVLink_heartbeat_message(6, 8, 0, 0, 0, 3))
            if speed is not None:
                # 沿【当前航向】下发速度。注意不能发固定的北向速度：
                # 模块的 v_sp 是投影到航向的，固定北向在 yaw≈90° 时投影≈ 0。
                self.set_vel(speed * math.cos(self.yaw), speed * math.sin(self.yaw))
            try:
                while True:
                    data, _ = self.s.recvfrom(65535)
                    for m in self.mav.parse_buffer(data) or []:
                        t = m.get_type()
                        if t == "LOCAL_POSITION_NED":
                            self.x, self.y, self.z = m.x, m.y, m.z
                            self.vn, self.ve = m.vx, m.vy
                        elif t == "ATTITUDE":
                            self.yaw = m.yaw
            except (BlockingIOError, OSError):
                pass
            time.sleep(0.02)


def read_joint_positions():
    env = dict(os.environ, GZ_PARTITION=PARTITION)
    out = subprocess.run(["gz", "topic", "-e", "-t", "/airground/joint_state", "-n", "1"],
                         capture_output=True, text=True, timeout=10, env=env).stdout

    pos = {}
    for blk in out.split("joint {")[1:]:
        m = re.search(r'name:\s*"([^"]+)"', blk)
        if not m:
            continue
        name = m.group(1)
        pm = re.search(r"axis1\s*\{.*?position:\s*(-?[\d.eE+\-]+)", blk, re.S)
        if pm:
            pos[name] = float(pm.group(1))
    return pos


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hold", type=float, default=0.0,
                    help=">0 时测完后继续保持 0.6 m/s 该秒数，便于在 pxh 里查 status")
    ap.add_argument("--speed", type=float, default=0.6)
    ap.add_argument("--arm-deg", type=float, default=34.0,
                    help="地面摆臂角（度）")
    args = ap.parse_args()

    link = Link()
    link.pump(1.0)

    print(f"① 摆臂 → {args.arm_deg:.0f}°（187 param7=1）")
    link.cmd(187, args.arm_deg / 26.0 - 1.0, 0, 0, 0, 0, 0, 1.0)
    link.pump(3.5)
    p = read_joint_positions()
    print(f"   servo_0 = {math.degrees(p.get('servo_0', float('nan'))):.2f}°  "
          f"servo_1 = {math.degrees(p.get('servo_1', float('nan'))):.2f}°")

    print("② 档位 → 地面（187 param7=2），等 2 s")
    link.cmd(187, 1.0, 0, 0, 0, 0, 0, 2.0)
    link.pump(2.0)

    print("③ 解锁 → 切 EXTERNAL1（模块会开始驱动）")
    link.cmd(400, 1.0)
    link.pump(0.6)
    link.cmd(176, 1.0, PX4_CUSTOM_MAIN_AUTO, float(PX4_CUSTOM_SUB_EXTERNAL1))
    link.pump(0.5)

    print("④ 下发 0.6 m/s，采 3 次关节角（间隔 1 s）算角速度\n")
    link.set_vel(0.6, 0.0)
    link.pump(1.0, speed=0.6)

    pos0 = (link.x, link.y, link.yaw)
    p1 = read_joint_positions()
    link.pump(1.0, speed=0.6)
    p2 = read_joint_positions()
    link.pump(1.0, speed=0.6)
    p3 = read_joint_positions()
    pos1 = (link.x, link.y, link.yaw)

    print(f"位姿：(x,y) {pos0[0]:+.3f},{pos0[1]:+.3f} → {pos1[0]:+.3f},{pos1[1]:+.3f}"
          f"   yaw {math.degrees(pos0[2]):+.1f}° → {math.degrees(pos1[2]):+.1f}°")
    dist = math.hypot(pos1[0] - pos0[0], pos1[1] - pos0[1])
    print(f"   3 s 位移 {dist:.3f} m（期望 ~1.2 m）；实测车速 vn={link.vn:+.3f}\n")

    print(f"{'关节':>10} {'t1->t2':>12} {'t2->t3':>12}")
    for j in PROPS + WHEELS + ["servo_0"]:
        if all(j in p for p in (p1, p2, p3)):
            d12 = p2[j] - p1[j]
            d23 = p3[j] - p2[j]
            print(f"{j:>10} {d12:+12.4f} {d23:+12.4f}")

    print("\n判读：")
    print("  桨(joint3..6) 转、轮(joint7..10) 不转 → mux 还在 AIR，档位没生效")
    print("  轮转、桨不转                        → 档位置位正常")
    print(f"  参考：{args.speed:.2f} m/s 对应轮关节角速度 = {args.speed / 0.04:.1f} rad/s")

    if args.hold > 0.0:
        print(f"\n保持 {args.speed:.2f} m/s 共 {args.hold:.0f} s（现在去 pxh 跑 `airground_transition status`）")
        link.pump(args.hold, speed=args.speed)
        print(f"保持结束：位移累计 x={link.x:+.3f} y={link.y:+.3f}  vn={link.vn:+.3f}")

    link.cmd(400, 0.0)
    link.pump(0.8)
    return 0


if __name__ == "__main__":
    sys.exit(main())
