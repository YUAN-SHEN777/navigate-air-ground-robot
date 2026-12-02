#!/usr/bin/env python3
"""
ekf_check.py —— 三方对照：EKF 速度 vs Gazebo 真值 vs 轮子转速换算

为什么要做这个
--------------
地面速度闭环用的是 `vehicle_local_position.vx/vy`。如果这个量本身不可信
（滞后、尺度偏差、地面打滑时估计漂移），那闭环的所有判据都不成立
—— 现象就是「指令 1.2 读到 0.165，下一级指令 0.3 却读到 1.458」。

三个独立来源
------------
  1. EKF        : MAVLink LOCAL_POSITION_NED 的 x/y/vx/vy
  2. Gazebo 真值 : /world/<world>/pose/info 里模型根节点的位姿
                  ⚠️ Gazebo 是 ENU，EKF 是 NED：
                     NED_north = ENU_y, NED_east = ENU_x
  3. 轮速换算   : /airground/joint_state 里 joint7..10 的角速度 × R

用法
----
    GZ_PARTITION=fold python3 ekf_check.py [--speed 0.6] [--hold 15]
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
LOCAL = 14560
PARTITION = os.environ.get("GZ_PARTITION", "fold")

PX4_CUSTOM_MAIN_AUTO = 4
PX4_CUSTOM_SUB_EXTERNAL1 = 11

WHEEL_R = 0.04
WHEELS = ["joint7", "joint8", "joint9", "joint10"]


def gz_env():
    return dict(os.environ, GZ_PARTITION=PARTITION)


def gz_model_pos():
    """模型根节点在 ENU 世界系的位置"""
    out = subprocess.run(["gz", "topic", "-e", "-t", "/world/airground/pose/info", "-n", "1"],
                         capture_output=True, text=True, timeout=15, env=gz_env()).stdout
    for blk in out.split("pose {")[1:]:
        m = re.search(r'name:\s*"([^"]+)"', blk)
        if m and m.group(1).startswith("airground"):
            p = re.search(r"position\s*\{(.*?)\}", blk, re.S)
            if p:
                s = p.group(1)
                xs = re.search(r"x:\s*(-?[\d.eE+\-]+)", s)
                ys = re.search(r"y:\s*(-?[\d.eE+\-]+)", s)
                zs = re.search(r"z:\s*(-?[\d.eE+\-]+)", s)
                if xs and ys:
                    return (float(xs.group(1)), float(ys.group(1)),
                            float(zs.group(1)) if zs else float("nan"))
    return None


def gz_wheel_omega(dt=1.0):
    """两次采样差分求轮关节角速度（joint_state 的 axis1.velocity 实测不被填充）"""
    def read():
        out = subprocess.run(["gz", "topic", "-e", "-t", "/airground/joint_state", "-n", "1"],
                             capture_output=True, text=True, timeout=15, env=gz_env()).stdout
        pos = {}
        for blk in out.split("joint {")[1:]:
            m = re.search(r'name:\s*"([^"]+)"', blk)
            pm = re.search(r"axis1\s*\{.*?position:\s*(-?[\d.eE+\-]+)", blk, re.S)
            if m and pm:
                pos[m.group(1)] = float(pm.group(1))
        return pos

    a = read()
    time.sleep(dt)
    b = read()
    return {j: (b[j] - a[j]) / dt for j in WHEELS if j in a and j in b}


class Link:
    def __init__(self):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.s.bind(("127.0.0.1", LOCAL))
        self.s.setblocking(False)
        self.mav = mav_common.MAVLink(None, srcSystem=255, srcComponent=0)
        self.mav.robust_parsing = True
        self.x = self.y = self.z = float("nan")
        self.vn = self.ve = float("nan")
        self.yaw = 0.0
        self.armed = None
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

    def ekf_speed(self):
        return self.vn * math.cos(self.yaw) + self.ve * math.sin(self.yaw)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--speed", type=float, default=0.6)
    ap.add_argument("--hold", type=float, default=15.0)
    ap.add_argument("--arm-deg", type=float, default=34.0)
    args = ap.parse_args()

    link = Link()

    try:
        t_wait = time.time()
        while time.time() - t_wait < 40.0:
            link.pump(0.2)
            if abs(link.z) < 1.0 and link.armed is not None:
                break
        else:
            print("SITL 40 s 内未就绪，退出。")
            return 1

        # 顺序：先解锁（187 未解锁无效）→ 摆臂 → 档位 → ext1
        link.cmd(400, 1.0)
        link.pump(0.6)
        link.cmd(187, args.arm_deg / 26.0 - 1.0, 0, 0, 0, 0, 0, 1.0)
        link.pump(3.5)
        link.cmd(187, 1.0, 0, 0, 0, 0, 0, 2.0)
        link.pump(1.8)
        link.cmd(176, 1.0, PX4_CUSTOM_MAIN_AUTO, float(PX4_CUSTOM_SUB_EXTERNAL1))
        link.pump(0.6)
        print(f"armed={link.armed}  yaw={math.degrees(link.yaw):.1f}°  "
              f"指令 {args.speed:.2f} m/s\n")

        # 起点：EKF + Gazebo 真值
        link.pump(1.0, args.speed)
        ekf0 = (link.x, link.y)
        gz0 = gz_model_pos()
        t_start = time.time()

        # 跑一段，中途采轮速
        link.pump(args.hold / 2, args.speed)
        omega = gz_wheel_omega(1.0)
        link.pump(args.hold / 2, args.speed)

        t_end = time.time()
        ekf1 = (link.x, link.y)
        gz1 = gz_model_pos()
        ekf_v = link.ekf_speed()
        dt = t_end - t_start

        d_ekf = math.hypot(ekf1[0] - ekf0[0], ekf1[1] - ekf0[1])
        # ENU → NED: north = enu_y, east = enu_x
        d_gz = math.hypot(gz1[1] - gz0[1], gz1[0] - gz0[0]) if (gz0 and gz1) else float("nan")
        w_mean = sum(omega.values()) / len(omega) if omega else float("nan")

        print(f"时长 {dt:.1f} s")
        print(f"  ① EKF  位移 {d_ekf:6.2f} m  → 均速 {d_ekf / dt:.3f} m/s"
              f"   （瞬时读数 {ekf_v:+.3f}）")
        print(f"  ② GZ 真位移 {d_gz:6.2f} m  → 均速 {d_gz / dt:.3f} m/s")
        print(f"  ③ 轮速   平均 ω={w_mean:+.2f} rad/s → v={abs(w_mean) * WHEEL_R:.3f} m/s")
        print()
        if d_gz > 0.1:
            print(f"**EKF / 真值 = {d_ekf / d_gz:.3f}**   "
                  f"**轮速 / 真值 = {abs(w_mean) * WHEEL_R / (d_gz / dt):.3f}**")
            print("  EKF/真值 ≈ 1  → EKF 可信；明显偏离 → 闭环判据不成立")
            print("  轮速/真值 > 1 → 轮子在打滑")
        else:
            print("位移太小，无法判读")

    finally:
        link.cmd(400, 0.0)
        link.pump(0.8)

    return 0


if __name__ == "__main__":
    sys.exit(main())
