#!/usr/bin/env python3
"""
hover_test.py —— 悬停品质测试（用于 A/B 对比 IMU 振动底噪对姿态的影响）

流程
----
  切 AUTO.TAKEOFF → 解锁 → 自动爬升 → 切 Position → 悬停 N 秒 → AUTO.LAND → 上锁

悬停期间以 ~50 Hz 记录 ATTITUDE + LOCAL_POSITION_NED，
结束后统计算幅度（max−min）与标准差。

判读基准（4030 机架、出厂增益、无振动底噪、27 s 悬停，历史实测）
    z 幅度 0.055 m · x 幅度 0.060 m · roll 0.571° · pitch 0.464°

用法
----
    python3 hover_test.py [--hold 30] [-o out.json]
"""

import argparse
import json
import math
import socket
import statistics
import sys
import time

from pymavlink.dialects.v20 import common as mav_common

PORT = 18570
LOCAL = 14556          # 独立端口，避开 QGC(14550) / joystick_drive(14551) / 14553~14555


class Link:
    def __init__(self):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.s.bind(("127.0.0.1", LOCAL))
        self.s.setblocking(False)
        self.mav = mav_common.MAVLink(None, srcSystem=255, srcComponent=0)
        self.mav.robust_parsing = True
        self.armed = None
        self.x = self.y = self.z = float("nan")
        self.vn = self.ve = self.vd = float("nan")
        self.roll = self.pitch = self.yaw = float("nan")
        self.samples = []

    def send(self, m):
        try:
            self.s.sendto(m.pack(self.mav), ("127.0.0.1", PORT))
        except OSError:
            pass

    def cmd(self, c, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
        self.send(mav_common.MAVLink_command_long_message(
            1, 1, c, 0, p1, p2, p3, p4, p5, p6, p7))

    def drain(self, record=False):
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
                    self.vn, self.ve, self.vd = m.vx, m.vy, m.vz
                elif t == "ATTITUDE":
                    self.roll, self.pitch, self.yaw = m.roll, m.pitch, m.yaw
                    if record and not math.isnan(self.z):
                        self.samples.append((self.z, self.x, self.y,
                                             m.roll, m.pitch))

    def run(self, secs, record=False):
        t_end = time.time() + secs
        while time.time() < t_end:
            self.send(mav_common.MAVLink_heartbeat_message(6, 8, 0, 0, 0, 3))
            self.drain(record)
            time.sleep(0.02)


def span(v):
    return max(v) - min(v) if v else float("nan")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hold", type=float, default=30.0, help="悬停记录秒数")
    ap.add_argument("--takeoff-z", type=float, default=2.0)
    ap.add_argument("-o", "--out", default="hover.json")
    args = ap.parse_args()

    link = Link()

    # ---- 等 SITL 就绪 ----
    t_wait = time.time()
    while time.time() - t_wait < 40.0:
        link.run(0.2)
        if abs(link.z) < 1.0 and link.armed is not None:
            break
    else:
        print("SITL 40 s 内未就绪，退出。")
        return 1

    link.cmd(176, 1.0, 4.0, 2.0)       # DO_SET_MODE: AUTO.TAKEOFF
    link.run(1.0)
    link.cmd(400, 1.0)                 # ARM
    link.run(1.5)
    if link.armed is False:
        print("⚠️ 解锁失败，检查健康检查项")
        return 2
    link.run(9.0)                      # 自动爬升
    link.cmd(176, 1.0, 3.0, 0.0)       # DO_SET_MODE: POSCTL
    link.run(3.0)                      # 稳定
    z_start = link.z

    print(f"悬停开始：z={link.z:+.2f} m  roll={math.degrees(link.roll):+.2f}°  "
          f"pitch={math.degrees(link.pitch):+.2f}°")
    link.run(args.hold, record=True)
    print(f"悬停结束：z={link.z:+.2f} m（Δ={link.z - z_start:+.2f} m）")

    link.cmd(176, 1.0, 4.0, 6.0)       # AUTO.LAND
    link.run(6.0)
    link.cmd(400, 0.0)                 # DISARM
    link.run(1.0)

    # ---- 统计 ----
    if len(link.samples) < 100:
        print(f"样本太少（{len(link.samples)}），无法统计。")
        return 3

    z = [s[0] for s in link.samples]
    x = [s[1] for s in link.samples]
    y = [s[2] for s in link.samples]
    r = [math.degrees(s[3]) for s in link.samples]
    p = [math.degrees(s[4]) for s in link.samples]

    def d(v):
        return statistics.pstdev(v)

    print(f"\n样本 {len(link.samples)} 帧\n")
    print(f"{'量':<8}{'幅度':>10}{'标准差':>10}")
    print(f"{'z':<8}{span(z):>9.3f}m{d(z):>9.4f}")
    print(f"{'x':<8}{span(x):>9.3f}m{d(x):>9.4f}")
    print(f"{'y':<8}{span(y):>9.3f}m{d(y):>9.4f}")
    print(f"{'roll':<8}{span(r):>9.3f}°{d(r):>9.4f}")
    print(f"{'pitch':<8}{span(p):>9.3f}°{d(p):>9.4f}")
    print()
    print("判读基准（无振动底噪，4030 机架出厂增益 27 s 悬停）："
          "z 0.055 m / x 0.060 m / roll 0.571° / pitch 0.464°")

    with open(args.out, "w") as f:
        json.dump(dict(samples=len(link.samples),
                       z_span=span(z), z_std=d(z),
                       x_span=span(x), x_std=d(x),
                       y_span=span(y), y_std=d(y),
                       roll_span=span(r), roll_std=d(r),
                       pitch_span=span(p), pitch_std=d(p),
                       raw=link.samples), f)
    print(f"\n已保存 {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
