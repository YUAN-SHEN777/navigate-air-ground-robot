#!/usr/bin/env python3
"""
speed_sweep.py —— 扫摆臂角，测各角度的最大地面速度

为什么会有上限
--------------
轮子装在摆臂上，髋关节轴是斜的。摆臂 θ 时轮轴在 body 系为
(0, sinθ, ±cosθ)，只有 y 分量产生前进速度：

        v = ω · R · sinθ

所以硬上限：

        v_max(θ) = (wheel_max_omega / gear_ratio) · R · sinθ
                 = (2400/64) · 0.04 · sinθ = 1.5·sinθ   [m/s]

θ=34° → 0.84 m/s；θ=52° → 1.18 m/s。
本脚本实测这个关系，用来验证模块里的 sin(θ) 补偿是否正确。

流程
----
  1. 档位 → 地面，解锁，切 EXTERNAL1
  2. 对每个摆臂角：发 187 param7=1 → 等舵机斜坡 → 指令 1.2 m/s（饱和）
     → 保持 N 秒 → 取稳态速度
  3. 输出 角度 / sinθ / 理论顶速 / 实测顶速 / 比值

用法
----
    python3 speed_sweep.py [--angles 34,40,46,52] [--hold 6]
"""

import argparse
import math
import socket
import sys
import time

from pymavlink.dialects.v20 import common as mav_common

PORT = 18570
LOCAL = 14559

PX4_CUSTOM_MAIN_AUTO = 4
PX4_CUSTOM_SUB_EXTERNAL1 = 11

WHEEL_MAX_OMEGA = 2400.0
GEAR_RATIO = 64.0
WHEEL_R = 0.04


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
        self.z = float("nan")
        self.x = self.y = float("nan")
        self.vn = self.ve = float("nan")
        self.yaw = 0.0
        self.t0 = time.time()

    def send(self, m):
        try:
            self.s.sendto(m.pack(self.mav), ("127.0.0.1", PORT))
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
                    self.vn, self.ve = m.vx, m.vy
                elif t == "ATTITUDE":
                    self.yaw = m.yaw

    def pump(self, secs, speed=None):
        t_end = time.time() + secs
        while time.time() < t_end:
            self.send(mav_common.MAVLink_heartbeat_message(6, 8, 0, 0, 0, 3))
            if speed is not None:
                self.set_vel(speed * math.cos(self.yaw), speed * math.sin(self.yaw))
            self.drain()
            time.sleep(0.02)

    def speed(self):
        return self.vn * math.cos(self.yaw) + self.ve * math.sin(self.yaw)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--angles", default="34,40,46,52")
    ap.add_argument("--hold", type=float, default=6.0)
    ap.add_argument("--cmd", type=float, default=1.2, help="饱和指令值 (m/s)")
    ap.add_argument("--arm-wait", type=float, default=3.5)
    args = ap.parse_args()

    angles = [float(a) for a in args.angles.split(",") if a.strip()]
    link = Link()
    rows = []

    try:
        t_wait = time.time()
        while time.time() - t_wait < 40.0:
            link.pump(0.2)
            if abs(link.z) < 1.0 and link.armed is not None:
                break
        else:
            print("SITL 40 s 内未就绪，退出。")
            return 1

        print(f"就绪：yaw={math.degrees(link.yaw):.1f}°")

        # 档位 → 地面（摆臂角在后面逐个设置）
        link.cmd(187, 1.0, 0, 0, 0, 0, 0, 2.0)
        link.pump(1.8)

        link.cmd(400, 1.0)
        link.pump(0.6)
        link.cmd(176, 1.0, PX4_CUSTOM_MAIN_AUTO, float(PX4_CUSTOM_SUB_EXTERNAL1))
        link.pump(0.5)
        print(f"armed={link.armed}  mode=0x{link.custom_mode:08x}\n")

        for ang in angles:
            val = ang / 26.0 - 1.0
            link.cmd(187, val, 0, 0, 0, 0, 0, 1.0)
            link.pump(args.arm_wait)

            samples = []
            p0 = (link.x, link.y, link.yaw)
            t_start = time.time()
            while time.time() - t_start < args.hold:
                link.pump(0.02, args.cmd)
                samples.append(link.speed())
            dt = time.time() - t_start
            p1 = (link.x, link.y, link.yaw)

            # 取后半段均值当作稳态（前半段在加速）
            tail = samples[len(samples) // 2:]
            v_meas = sum(tail) / len(tail) if tail else float("nan")
            dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            v_path = dist / dt            # 真实路径速度（不受航向估计影响）
            dyaw = math.degrees(math.atan2(math.sin(p1[2] - p0[2]), math.cos(p1[2] - p0[2])))
            v_theory = WHEEL_MAX_OMEGA / GEAR_RATIO * WHEEL_R * math.sin(math.radians(ang))

            rows.append((ang, v_theory, v_meas, v_path))
            print(f"  摆臂 {ang:5.1f}°  sinθ={math.sin(math.radians(ang)):.3f}  "
                  f"理论 {v_theory:.3f}  "
                  f"投影 {v_meas:+.3f}  路径均速 {v_path:.3f} m/s  "
                  f"位移 {dist:5.2f} m  Δyaw {dyaw:+6.1f}°")

        # 停下
        link.pump(1.5, 0.0)

    finally:
        link.cmd(400, 0.0)
        link.pump(0.8)

    print("\n=== 汇总 ===")
    print(f"{'摆臂角':>8} {'sinθ':>7} {'理论顶速':>10} {'投影速度':>10} {'路径均速':>10} {'达成率':>8}")
    for ang, vt, vm, vp in rows:
        print(f"{ang:8.1f} {math.sin(math.radians(ang)):7.3f} {vt:10.3f} "
              f"{vm:10.3f} {vp:10.3f} {100.0 * vp / vt if vt else 0:7.0f}%")

    print("\n判读：以【路径均速】为准（投影速度在机体打转时会虚高）。")
    print("      随角度单调上升说明 sin(θ) 补偿正确（模块从 actuator_servos 自动读角）。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
