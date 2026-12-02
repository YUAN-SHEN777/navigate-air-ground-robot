#!/usr/bin/env python3
"""
fold_sweep.py —— 折展角 × 可控性扫描

问题
----
34° 空中折展会失控：1.2 m 折展后 vn 从 0.44 掉到 −0.14；0.3 m 折展后
+1.5 m/s 向上冲、爬升到 1.9 m。根因是 PX4 的 ControlAllocator 用写死的
`CA_ROTORx_PX/PY`（无 PZ、推力假设沿机体 −Z）做混控，不知道摆臂转了。

本脚本要回答：**PX4 到底能兜住多大的折展角？**

方法
----
同一次 SITL 会话里连续扫多个角度（不落地，避免二次起飞失败）：
    起飞 → Offboard 0.5 m/s 前飞 → 逐角度：
        稳定 4 s → 折展（梯形 0.7 s）→ 观察 4 s → 折回 0° → 稳定 4 s

指标（全部用 Gazebo 真值，不用 EKF）
    折展后 3 s 内：Δvz 峰值、Δvn 跌幅、roll/pitch 峰峰值、高度变化
    恢复段：vn 能否回到 0.5 m/s

用法
----
    GZ_PARTITION=fold python3 fold_sweep.py [--angles 0,15,20,25,30,34]

安全
----
真值高度 < 0.5 m 或 |roll| > 55° 立即中止 → 切 Position → AUTO.LAND
"""

import argparse
import math
import os
import re
import socket
import subprocess
import sys
import time

import numpy as np
from pymavlink.dialects.v20 import common as mav_common

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "001-touchdown"))

PORT = 18570
LOCAL = 14558
PARTITION = os.environ.get("GZ_PARTITION", "fold")
GZ_WORLD = "airground"

PX4_MAIN_AUTO = 4
PX4_MAIN_OFFBOARD = 6
PX4_MAIN_POSCTL = 3
PX4_SUB_EXTERNAL1 = 11


# ---------------------------------------------------------------- 真值录制
def _q2R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def euler_deg(q):
    R = _q2R(q)
    roll = math.degrees(math.atan2(R[2, 1], R[2, 2]))
    pitch = math.degrees(-math.asin(max(-1.0, min(1.0, R[2, 0]))))
    return roll, pitch


class Truth:
    """后台 gz topic -e 录 pose/info，实时取模型世界位姿（模型系 → 世界）"""

    def __init__(self, path):
        self.path = path
        self.proc = None
        self.fh = None

    def start(self):
        env = dict(os.environ, GZ_PARTITION=PARTITION)
        self.fh = open(self.path, "w")
        self.proc = subprocess.Popen(
            ["stdbuf", "-oL", "gz", "topic", "-e", "-t",
             "/world/%s/pose/info" % GZ_WORLD],
            stdout=self.fh, stderr=subprocess.DEVNULL, env=env)
        return self

    def stop(self):
        if self.proc:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        if self.fh:
            self.fh.close()

    def latest(self):
        """返回 (t_sim, pos[3], quat[4]) 世界系；失败 None"""
        try:
            size = os.path.getsize(self.path)
        except OSError:
            return None
        if size < 2000:
            return None
        try:
            with open(self.path, "rb") as f:
                f.seek(max(0, size - 24000))
                buf = f.read().decode("utf-8", "ignore")
        except OSError:
            return None
        ch = buf.split("header {")[-2:]
        if len(ch) < 2:
            return None
        blk = ch[0]
        m = re.search(r"stamp\s*\{\s*sec:\s*(-?\d+)\s*nsec:\s*(-?\d+)", blk)
        ts = (int(m.group(1)) + int(m.group(2)) * 1e-9) if m else None
        pm = re.search(r'\npose \{\s*name:\s*"airground_0"(.*?)\n\}', blk, re.S)
        if not pm:
            return None
        b = pm.group(1)

        def g(sec, key, dflt):
            s = re.search(sec + r"\s*\{(.*?)\}", b, re.S)
            if not s:
                return dflt
            mm = re.search(key + r":\s*(-?[\d.eE+\-]+)", s.group(1))
            return float(mm.group(1)) if mm else dflt

        pos = np.array([g("position", "x", 0.0), g("position", "y", 0.0),
                        g("position", "z", 0.0)])
        quat = np.array([g("orientation", "x", 0.0), g("orientation", "y", 0.0),
                         g("orientation", "z", 0.0), g("orientation", "w", 1.0)])
        return ts, pos, quat


import re  # noqa: F401  （Truth.latest / load_pose 里用到）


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
        self.cm = 0
        self.z = float("nan")

    def send(self, m):
        try:
            self.s.sendto(m.pack(self.mav), ("127.0.0.1", PORT))
        except OSError:
            pass

    def cmd(self, c, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
        self.send(mav_common.MAVLink_command_long_message(
            1, 1, c, 0, p1, p2, p3, p4, p5, p6, p7))

    def set_vel(self, vn, ve, vd):
        self.send(mav_common.MAVLink_set_position_target_local_ned_message(
            int((time.time() - self.t0) * 1000) % (2 ** 32), 1, 1,
            mav_common.MAV_FRAME_LOCAL_NED, 7 | 2048,
            0.0, 0.0, 0.0, vn, ve, vd, 0.0, 0.0, 0.0, 0.0, 0.0))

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
                    self.cm = m.custom_mode
                elif t == "LOCAL_POSITION_NED":
                    self.z = m.z

    def pump(self, secs, vn=0.0, ve=0.0, vd=0.0):
        t_end = time.time() + secs
        while time.time() < t_end:
            self.send(mav_common.MAVLink_heartbeat_message(6, 8, 0, 0, 0, 3))
            self.set_vel(vn, ve, vd)
            self.drain()
            time.sleep(0.02)


# ---------------------------------------------------------------- 折展曲线
def trap_deg(t, total, T=0.70, acc=0.25):
    if T <= 0:
        return float(total)
    ta = max(1e-6, acc * T)
    if 2 * ta >= T:
        ta = T / 2
    vpk = total / (T - ta)
    a = vpk / ta
    if t <= 0:
        return 0.0
    if t >= T:
        return float(total)
    if t < ta:
        return 0.5 * a * t * t
    if t < T - ta:
        return 0.5 * a * ta * ta + vpk * (t - ta)
    tau = T - t
    return total - 0.5 * a * tau * tau


def fold_to(link, from_deg, to_deg, T=0.70, speed=0.5, vd=0.0):
    """梯形曲线把摆臂从 from 移到 to（只在变化 ≥0.5° 时发 187）

    vd 是【同时】下发的下降速率（NED，正下负上）。用它可以把折展引起的
    +0.2 m/s 向上速度偏置抵消掉。
    """
    t0 = time.time()
    span = to_deg - from_deg
    last = -999.0
    while True:
        el = time.time() - t0
        d = trap_deg(el, abs(span), T)
        deg = from_deg + math.copysign(d, span) if span != 0 else to_deg
        if abs(deg - last) >= 0.5 or el >= T:
            link.cmd(187, deg / 26.0 - 1.0, 0, 0, 0, 0, 0, 1.0)
            last = deg
        if el >= T:
            break
        link.pump(0.02, speed, 0.0, vd)


# ---------------------------------------------------------------- 主流程
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--angles", default="0,15,20,25,30,34")
    ap.add_argument("--speed", type=float, default=0.5)
    ap.add_argument("--fold-s", type=float, default=0.70)
    ap.add_argument("--settle", type=float, default=4.0)
    ap.add_argument("--observe", type=float, default=4.0)
    ap.add_argument("--out", default="/tmp/fold_sweep")
    args = ap.parse_args()

    angles = [float(x) for x in args.angles.split(",") if x.strip()]
    os.makedirs(args.out, exist_ok=True)

    link = Link()
    truth = Truth(os.path.join(args.out, "pose.txt")).start()
    # Truth 在 Link 之后才启动，两者时钟差要记下来，否则离线指标全错位
    t_truth0 = time.time() - link.t0

    # 等就绪
    t_wait = time.time()
    while time.time() - t_wait < 40.0:
        link.pump(0.2)
        if abs(link.z) < 1.0 and link.armed is not None:
            break
    else:
        print("SITL 40 s 内未就绪，退出。")
        return 1

    # 起飞
    link.cmd(176, 1.0, PX4_MAIN_AUTO, 2.0)
    link.pump(1.0)
    link.cmd(400, 1.0)
    link.pump(1.5)
    if link.armed is False:
        print("解锁失败，退出。")
        return 2
    link.pump(9.0)
    print(f"起飞后 EKF z={link.z:.2f} m")

    # Offboard（带重试）
    ok = False
    for k in range(6):
        for _ in range(20):
            link.set_vel(0.0, 0.0, 0.0)
            link.pump(0.02)
        link.cmd(176, 1.0, PX4_MAIN_OFFBOARD, 0.0)
        link.pump(0.35, 0.0, 0.0, 0.0)
        if ((link.cm >> 16) & 0xFF) == PX4_MAIN_OFFBOARD:
            ok = True
            print(f"Offboard 就绪（第 {k + 1} 次）")
            break
        print(f"  Offboard 被拒（0x{link.cm:08x}），重试…")
    if not ok:
        print("进不了 Offboard，退出。")
        return 3

    # 加速到巡航速度
    for k in range(26):
        link.pump(0.04, args.speed * k / 25, 0.0, 0.0)
    link.pump(2.0, args.speed, 0.0, 0.0)
    print(f"巡航 {args.speed} m/s\n")

    # 基线（0°）也走一遍同样的时间轴
    marks = []       # (angle, t_start, t_fold, t_end)
    cur = 0.0
    results = []

    def safe():
        lt = truth.latest()
        if lt is None:
            return True
        _, pos, quat = lt
        roll, _ = euler_deg(quat)
        return (pos[2] > 0.5) and (abs(roll) < 55.0)

    for ang in angles:
        if not safe():
            print("⚠️ 安全中止（高度或横滚超限）")
            break
        t_seg = time.time() - link.t0
        if ang != cur:
            print(f"→ 折到 {ang:.0f}° …", flush=True)
            fold_to(link, cur, ang, args.fold_s, args.speed)
            t_fold = time.time() - link.t0
            cur = ang
        else:
            t_fold = t_seg
            print(f"→ 基线 {ang:.0f}°（不动作）…", flush=True)

        # 观察窗：折展后 args.observe 秒
        link.pump(args.observe, args.speed, 0.0, 0.0)
        t_end = time.time() - link.t0
        marks.append((ang, t_seg, t_fold, t_end))

        # 折回 0°（最后一个角度不用）
        if ang != angles[-1] and abs(ang) > 0.5:
            print(f"   折回 0° …", flush=True)
            fold_to(link, cur, 0.0, args.fold_s, args.speed)
            cur = 0.0
            link.pump(args.settle, args.speed, 0.0, 0.0)

    # 收尾：Position → AUTO.LAND → 上锁
    link.cmd(176, 1.0, PX4_MAIN_POSCTL, 0.0)
    link.pump(0.5)
    link.cmd(176, 1.0, PX4_MAIN_AUTO, 6.0)
    link.pump(7.0)
    link.cmd(400, 0.0)
    link.pump(1.0)
    truth.stop()

    # ---------------- 离线分析 ----------------
    print("\n" + "=" * 78)
    print("折展角 × 可控性（全部 Gazebo 真值）")
    print("=" * 78)
    t, pos, quat = load_pose(os.path.join(args.out, "pose.txt"))
    if t is None:
        print("pose.txt 解析失败")
        return 4
    t = t - t[0]
    dt = np.gradient(t)
    vn = np.gradient(pos[:, 1], t)     # ENU y = NED north
    ve = np.gradient(pos[:, 0], t)
    vz = np.gradient(pos[:, 2], t)
    rp = np.array([euler_deg(q) for q in quat])
    roll, pitch = rp[:, 0], rp[:, 1]

    # link.t0 与 pose 时间轴对齐：用最后一段（落地静止）不好用，改用录制起点
    print(f"\n{'折角':>6}{'Δvz峰':>10}{'Δvn跌幅':>10}{'|roll|峰':>10}"
          f"{'|pitch|峰':>10}{'高度变化':>10}{'恢复vn':>10}")
    base_vn = np.median(vn[(t > 2) & (t < 6)])
    for (ang, t_seg, t_fold, t_end) in marks:
        # t_seg/t_fold 是相对 link.t0；pose 的 t 是相对录制起点，
        # 两者相差 t_truth0（Truth 启动晚于 Link 创建）。
        off = t_truth0
        m = (t >= t_fold - 0.2 + off) & (t <= t_end + off)
        if not m.any():
            continue
        r = m & (t <= t_fold + 3.0 + off)
        print(f"{ang:6.0f}{np.max(np.abs(vz[r])):10.2f}"
              f"{base_vn - np.min(vn[r]):10.2f}"
              f"{np.max(np.abs(roll[r])):10.1f}"
              f"{np.max(np.abs(pitch[r])):10.1f}"
              f"{pos[m, 2].max() - pos[m, 2].min():10.2f}"
              f"{np.median(vn[(t >= t_end - 1.0 + off) & (t <= t_end + off)]):10.2f}")

    print(f"\n基线前飞 vn = {base_vn:.3f} m/s")
    print("判读：Δvz峰 / Δvn跌幅 / 姿态峰 随折角增大而变差；"
          "「恢复vn」明显偏离 0.5 说明折展后没回到指令速度")
    return 0


def load_pose(path):
    txt = open(path, errors="ignore").read()
    chunks = re.split(r"\nheader \{", "\n" + txt)[1:]
    ts, ps, qs = [], [], []
    for ch in chunks:
        m = re.search(r"stamp\s*\{\s*sec:\s*(-?\d+)\s*nsec:\s*(-?\d+)", ch)
        pm = re.search(r'\npose \{\s*name:\s*"airground_0"(.*?)\n\}', ch, re.S)
        if not m or not pm:
            continue
        b = pm.group(1)

        def g(sec, key, dflt):
            s = re.search(sec + r"\s*\{(.*?)\}", b, re.S)
            if not s:
                return dflt
            mm = re.search(key + r":\s*(-?[\d.eE+\-]+)", s.group(1))
            return float(mm.group(1)) if mm else dflt

        ts.append(int(m.group(1)) + int(m.group(2)) * 1e-9)
        ps.append([g("position", "x", 0.0), g("position", "y", 0.0),
                   g("position", "z", 0.0)])
        qs.append([g("orientation", "x", 0.0), g("orientation", "y", 0.0),
                   g("orientation", "z", 0.0), g("orientation", "w", 1.0)])
    if not ts:
        return None, None, None
    return np.array(ts), np.array(ps), np.array(qs)


if __name__ == "__main__":
    sys.exit(main())
