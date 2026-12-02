#!/usr/bin/env python3
"""
wheel_dir.py —— 用几何直接求 <wheel_signs>（不靠试错）

原理
----
  轮子接地点速度  v = ω_vec × r,  r = 轮心→接地点 = (0,0,-R)（body 系）
  取 v 在 body-x（车头方向）的分量：>0 表示“正控制量 → 前进”，sign 取 +1；否则 -1。

⚠️ 必须在【摆臂已放到工作角】时测。摆臂 0° 时轮盘平面朝上，关节轴是竖直的
   （body 系 (0,0,±1)），此时算出来的 v 恒为 0 —— 测不出结论。

用法
----
    GZ_PARTITION=fold python3 wheel_dir.py [--arm-deg 34]
"""

import argparse
import math
import os
import re
import socket
import subprocess
import time

from pymavlink.dialects.v20 import common as mav_common

PORT = 18570
LOCAL = 14558
PARTITION = os.environ.get("GZ_PARTITION", "fold")

LINKS = [("link5", -1, "joint7"), ("link6", 1, "joint8"),
         ("link7", -1, "joint9"), ("link8", 1, "joint10")]


def gz_pose():
    env = dict(os.environ, GZ_PARTITION=PARTITION)
    out = subprocess.run(["gz", "topic", "-e", "-t", "/world/airground/pose/info", "-n", "1"],
                         capture_output=True, text=True, timeout=15, env=env).stdout

    def num(s, key):
        m = re.search(key + r":\s*(-?[\d.eE+\-]+)", s)
        return float(m.group(1)) if m else 0.0

    poses = {}
    for blk in out.split("pose {")[1:]:
        nm = re.search(r'name:\s*"([^"]+)"', blk)
        if not nm:
            continue
        ori = re.search(r"orientation\s*\{(.*?)\}", blk, re.S)
        if ori:
            s = ori.group(1)
            poses[nm.group(1)] = (num(s, "x"), num(s, "y"), num(s, "z"), num(s, "w"))
    return poses


def qrot(q, v):
    x, y, z, w = q
    tx = 2 * (y * v[2] - z * v[1])
    ty = 2 * (z * v[0] - x * v[2])
    tz = 2 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + (y * tz - z * ty),
            v[1] + w * ty + (z * tx - x * tz),
            v[2] + w * tz + (x * ty - y * tx))


class Link:
    def __init__(self):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.s.bind(("127.0.0.1", LOCAL))
        self.s.setblocking(False)
        self.mav = mav_common.MAVLink(None, srcSystem=255, srcComponent=0)
        self.mav.robust_parsing = True

    def cmd(self, c, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
        try:
            self.s.sendto(mav_common.MAVLink_command_long_message(
                1, 1, c, 0, p1, p2, p3, p4, p5, p6, p7).pack(self.mav), ("127.0.0.1", PORT))
        except OSError:
            pass

    def pump(self, secs):
        t_end = time.time() + secs
        while time.time() < t_end:
            try:
                self.s.sendto(mav_common.MAVLink_heartbeat_message(6, 8, 0, 0, 0, 3).pack(self.mav),
                              ("127.0.0.1", PORT))
                while True:
                    self.s.recvfrom(65535)
            except (BlockingIOError, OSError):
                pass
            time.sleep(0.02)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arm-deg", type=float, default=34.0)
    ap.add_argument("--radius", type=float, default=0.04)
    args = ap.parse_args()

    link = Link()
    link.pump(1.0)

    print(f"① 摆臂 → {args.arm_deg:.0f}° + 解锁（摆臂只在解锁后生效）")
    link.cmd(187, args.arm_deg / 26.0 - 1.0, 0, 0, 0, 0, 0, 1.0)
    link.cmd(400, 1.0)
    link.pump(4.5)

    poses = gz_pose()
    body = poses.get("base_link")
    if not body:
        print("没读到 base_link 位姿")
        return 1

    print(f"   base_link 四元数 = {body}\n")
    print(f"{'关节':>8} {'子link':>7} {'轴(link系)':>10} {'轴(body系)':>28} "
          f"{'ω>0 接地点 vx':>14}  sign")
    signs = []
    for link_name, axis, joint in LINKS:
        q = poses.get(link_name)
        if not q:
            print(f"{joint}: 读不到 {link_name} 位姿")
            return 1

        aw = qrot(q, (0.0, 0.0, float(axis)))            # link 系 → world
        bx, by, bz, bw = body
        ab = qrot((-bx, -by, -bz, bw), aw)                # world → body 系

        # 车心速度 v_center = ω_vec × (0,0,+R)（不是接地点速度！）
        # 接地点静止 → v_center = -[ω × (0,0,-R)] = ω × (0,0,+R)
        vx = ab[1] * args.radius - ab[2] * 0.0
        sign = "+1" if vx > 0.0 else "-1"
        signs.append(sign)
        print(f"{joint:>8} {link_name:>7} {axis:>10} "
              f"({ab[0]:+6.3f},{ab[1]:+6.3f},{ab[2]:+6.3f}) {vx:>+13.4f}   {sign}")

    print(f"\n结论 → <wheel_signs>{' '.join(signs)}</wheel_signs>")

    link.cmd(400, 0.0)
    link.pump(0.8)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
