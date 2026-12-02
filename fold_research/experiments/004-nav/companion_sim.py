#!/usr/bin/env python3
"""
companion_sim.py —— 「伴飞计算机」导航算法实验（纯仿真验证）

目的
----
在**完全不动 PX4 一行代码**的前提下，验证「机载伴飞跑导航算法、PX4 只做执行」
这条架构的可行性。伴飞节点自己做：

    位置环 PID(pos → v)  +  航向环 P(heading → yaw_rate)
        → SET_POSITION_TARGET_LOCAL_NED(velocity + yaw_rate, type_mask=1991)

PX4 侧的 airground_transition 只做两件事（源码 `driveWheels()`）：
    v_sp = vN·cos(hdg) + vE·sin(hdg)     ← 把 NED 速度投影到车头
    w_sp = tsp.yawspeed                  ← 直接透传，闭环在伴飞侧

所以这套控制律以后原样搬到真机伴飞上，只需换定位源。

type_mask = 1991 = 0b0000111110000111
    忽略 position(1+2+4) / accel(64+128+256) / force(512) / yaw(1024)
    使用 velocity(bit3~5 不置位) + yaw_rate(bit11 不置位)

用法
----
    GZ_PARTITION=fold python3 companion_sim.py [--square 2.0] [--vmax 0.6]

输出
----
    每个航点的到位误差 / 耗时 / 航向误差，以及 Gazebo 真值轨迹
"""

import argparse
import json
import math
import os
import re
import socket
import subprocess
import sys
import time

from pymavlink.dialects.v20 import common as mav_common

PORT = 18570
LOCAL = 14557
PARTITION = os.environ.get("GZ_PARTITION", "fold")

PX4_CUSTOM_MAIN_AUTO = 4
PX4_CUSTOM_SUB_EXTERNAL1 = 11

# 伴飞侧控制器参数（真机上可直接沿用）
V_MAX = 0.60          # 巡航速度 m/s
W_MAX = 0.50          # 偏航角速度上限 rad/s（实测满舵约 0.52~0.59）
K_HEADING = 1.2       # 航向 P 增益 1/s
V_SLOW_R = 0.60       # 距目标 < 该半径时线性降速 m
ARRIVE_R = 0.15       # 到位判定半径 m

TYPE_MASK_VEL_YAW = 1991   # 见文件头


def gz_env():
    return dict(os.environ, GZ_PARTITION=PARTITION)


def gz_model_pos():
    """模型根节点在 Gazebo ENU 世界系的位置 (x_east, y_north, z_up)"""
    out = subprocess.run(
        ["gz", "topic", "-e", "-t", "/world/airground/pose/info", "-n", "1"],
        capture_output=True, text=True, timeout=15, env=gz_env()).stdout
    for blk in out.split("pose {")[1:]:
        m = re.search(r'name:\s*"([^"]+)"', blk)
        if m and m.group(1).startswith("airground"):
            p = re.search(r"position\s*\{(.*?)\}", blk, re.S)
            if p:
                s = p.group(1)
                def g(k):
                    mm = re.search(rf"{k}:\s*(-?[\d.eE+\-]+)", s)
                    return float(mm.group(1)) if mm else float("nan")
                return (g("x"), g("y"), g("z"))
    return None


def wrap_pi(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


class Link:
    def __init__(self):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.s.bind(("127.0.0.1", LOCAL))
        self.s.setblocking(False)
        self.mav = mav_common.MAVLink(None, srcSystem=255, srcComponent=0)
        self.mav.robust_parsing = True
        self.t0 = time.time()
        self.armed = None
        self.x = self.y = self.z = float("nan")
        self.vn = self.ve = float("nan")
        self.yaw = 0.0
        self._hb = 0

    def send(self, m):
        try:
            self.s.sendto(m.pack(self.mav), ("127.0.0.1", PORT))
        except OSError:
            pass

    def heartbeat(self):
        self.send(mav_common.MAVLink_heartbeat_message(6, 8, 0, 0, 0, 3))

    def cmd(self, c, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
        self.send(mav_common.MAVLink_command_long_message(
            1, 1, c, 0, p1, p2, p3, p4, p5, p6, p7))

    def set_msg_interval(self, msg_id, hz):
        self.cmd(511, msg_id, int(1e6 / hz) if hz > 0 else -1)

    def send_vel_yaw(self, vn, ve, yaw_rate):
        boot_ms = int((time.time() - self.t0) * 1000) % (2 ** 32)
        self.send(mav_common.MAVLink_set_position_target_local_ned_message(
            boot_ms, 1, 1, mav_common.MAV_FRAME_LOCAL_NED, TYPE_MASK_VEL_YAW,
            0.0, 0.0, 0.0,            # position 被忽略
            vn, ve, 0.0,              # 只用水平速度
            0.0, 0.0, 0.0,            # accel 被忽略
            0.0, yaw_rate))           # yaw 被忽略，yaw_rate 生效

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

    def pump(self, secs, vel=None):
        t_end = time.time() + secs
        while time.time() < t_end:
            self.heartbeat()
            if vel is not None:
                self.send_vel_yaw(*vel)
            self.drain()
            time.sleep(0.02)


def run_mission(link, waypoints, args):
    """航点跟踪：纯追踪 + 航向 P，日志全部带 PX4 时钟"""
    log = []
    results = []
    t_start = time.time()

    for idx, (tn, te) in enumerate(waypoints):
        t_wp = time.time()
        arrived = False
        while time.time() - t_wp < args.timeout:
            link.heartbeat()

            dn = tn - link.x
            de = te - link.y
            dist = math.hypot(dn, de)

            if dist < ARRIVE_R:
                arrived = True
                break

            # 航向：NED 下 atan2(E, N)，顺时针为正
            hdg_des = math.atan2(de, dn)
            err = wrap_pi(hdg_des - link.yaw)

            w_cmd = max(-W_MAX, min(W_MAX, K_HEADING * err))
            v_scale = max(0.0, math.cos(err))            # 打舵时降速
            v_scale *= min(1.0, dist / V_SLOW_R)         # 接近时降速
            v_cmd = args.vmax * v_scale

            # 沿【当前车头】发速度 -> PX4 投影后正好得到 v_cmd
            vn = v_cmd * math.cos(link.yaw)
            ve = v_cmd * math.sin(link.yaw)
            link.send_vel_yaw(vn, ve, w_cmd)
            link.drain()

            log.append(dict(t=time.time() - t_start, wp=idx,
                            n=link.x, e=link.y, yaw=link.yaw,
                            tn=tn, te=te, dist=dist,
                            v_cmd=v_cmd, w_cmd=w_cmd, hdg_err=err))
            time.sleep(0.05)

        # 到位：停车，记录真值
        link.pump(0.5, (0.0, 0.0, 0.0))
        gz = gz_model_pos()
        # ENU → NED: north = enu_y, east = enu_x
        err_ekf = math.hypot(link.x - tn, link.y - te)
        err_gz = math.hypot(gz[1] - tn, gz[0] - te) if gz else float("nan")
        results.append(dict(wp=idx, target=(tn, te), arrived=arrived,
                            t=time.time() - t_wp,
                            err_ekf=err_ekf, err_gz=err_gz,
                            yaw_deg=math.degrees(link.yaw)))
        print(f"  航点 {idx} ({tn:+.1f},{te:+.1f})  "
              f"{'到位' if arrived else '超时'}  "
              f"耗时 {time.time() - t_wp:5.1f} s  "
              f"误差 EKF {err_ekf:.3f} m / 真值 {err_gz:.3f} m  "
              f"朝向 {math.degrees(link.yaw):+7.1f}°")

    link.pump(1.0, (0.0, 0.0, 0.0))
    return log, results


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--square", type=float, default=2.0, help="方形边长 m")
    ap.add_argument("--vmax", type=float, default=V_MAX)
    ap.add_argument("--timeout", type=float, default=25.0, help="单航点超时 s")
    ap.add_argument("--arm-deg", type=float, default=34.0)
    ap.add_argument("-o", "--out", default="/tmp/companion_run.json")
    args = ap.parse_args()

    L = args.square
    waypoints = [(L, 0.0), (L, L), (0.0, L), (0.0, 0.0)]

    link = Link()

    # ---- 等 SITL 就绪 ----
    t_wait = time.time()
    while time.time() - t_wait < 40.0:
        link.pump(0.2)
        if abs(link.z) < 1.0 and link.armed is not None:
            break
    else:
        print("SITL 40 s 内未就绪，退出。")
        return 1

    # 提高位置/姿态流到 50 Hz（伴飞闭环需要）
    link.set_msg_interval(32, 50)     # LOCAL_POSITION_NED
    link.set_msg_interval(30, 50)     # ATTITUDE
    link.pump(0.5)

    # ---- 进入地面模式：解锁 -> 摆臂 34° -> 档位 -> ext1 ----
    link.cmd(400, 1.0)                                    # ARM
    link.pump(0.8)
    if link.armed is False:
        print("解锁失败，退出。")
        return 2
    link.cmd(187, args.arm_deg / 26.0 - 1.0, 0, 0, 0, 0, 0, 1.0)
    link.pump(3.5)
    link.cmd(187, 1.0, 0, 0, 0, 0, 0, 2.0)
    link.pump(1.8)
    link.cmd(176, 1.0, PX4_CUSTOM_MAIN_AUTO, float(PX4_CUSTOM_SUB_EXTERNAL1))
    link.pump(0.8)

    print(f"armed={link.armed}  起点 EKF=({link.x:+.3f},{link.y:+.3f})  "
          f"yaw={math.degrees(link.yaw):+.1f}°")
    gz0 = gz_model_pos()
    print(f"起点 Gazebo(ENU)=({gz0[0]:+.3f},{gz0[1]:+.3f})" if gz0 else "起点真值读取失败")

    # 先把 EKF 原点与真值原点对齐用（NED north = ENU y, east = ENU x）
    print(f"\n航点序列（NED）：{waypoints}   边长 {L} m   Vmax {args.vmax} m/s\n")

    log, results = run_mission(link, waypoints, args)

    # ---- 汇总 ----
    ok = [r for r in results if r["arrived"]]
    print("\n=== 汇总 ===")
    if ok:
        print(f"到位 {len(ok)}/{len(results)}")
        print(f"到位误差（Gazebo 真值）：平均 "
              f"{sum(r['err_gz'] for r in ok) / len(ok):.3f} m  "
              f"最大 {max(r['err_gz'] for r in ok):.3f} m")
        print(f"单段耗时：平均 {sum(r['t'] for r in ok) / len(ok):.1f} s")
    else:
        print("一个航点都没到")
    if log:
        he = [abs(x["hdg_err"]) for x in log]
        print(f"航向误差（行驶段）：平均 {math.degrees(sum(he) / len(he)):.1f}°  "
              f"最大 {math.degrees(max(he)):.1f}°")

    with open(args.out, "w") as f:
        json.dump(dict(args=vars(args), gz0=gz0, log=log, results=results), f)
    print(f"\n已保存 {args.out}")

    link.cmd(400, 0.0)
    link.pump(0.8)
    return 0


if __name__ == "__main__":
    sys.exit(main())
