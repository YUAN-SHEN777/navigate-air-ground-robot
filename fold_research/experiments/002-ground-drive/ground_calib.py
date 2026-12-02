#!/usr/bin/env python3
"""
ground_calib.py —— 地面差速标定 + 轮式里程计验证（不需要起飞）

对应规划里的 P1-a / P1-b / P1-c
    a) 直行标定：给恒定前向速度，测 ①真实速度 ②航向漂移 ③侧偏
    b) 转向标定：给 yaw_rate，测实际偏航率 → 反算增益
    c) 轮式里程计：从 /airground/joint_state 的四个轮速积分 (x,y,ψ)，
       与 Gazebo 真值对比漂移

复用 experiments/002-ground-speed 的 Link（socket / 心跳 / drain）

流程（不需要起飞）
    解锁 → 摆臂放到工作角 → 档位切地面 → EXT1 → 静置 → 直行 → 正转 → 反转

用法
    GZ_PARTITION=fold python3 ground_calib.py [--v 0.3] [--w 0.4]
"""

import argparse
import math
import os
import re
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "002-ground-speed"))

from ground_speed_test import (Link, PX4_CUSTOM_MAIN_AUTO,           # noqa: E402
                               PX4_CUSTOM_SUB_EXTERNAL1, PARTITION)
from pymavlink.dialects.v20 import common as mav_common              # noqa: E402

WHEEL_R = 0.040          # AT_WHEEL_R
WHEEL_TRACK = 0.165      # AT_WHEEL_TRACK

# ⚠️ 左右不要凭直觉分：URDF 是 FLU（**+y = 左**），而 servo_0 的 pose
#    y = −0.0275 → 它的子链 link9 在【右】侧；link10（y=+0.0275）在【左】。
#    实测验证：link9 后退 + link10 前进 → ENU 航向减小（顺时针/右转）。
SIDE9 = ("joint7", "joint9")      # 挂在 link9（右）
SIDE10 = ("joint8", "joint10")    # 挂在 link10（左）


class LinkW(Link):
    """在 Link 基础上加「偏航率指令」"""

    def set_vel_w(self, vn, ve, vd, yaw, yaw_rate):
        boot_ms = int((time.time() - self.t0) * 1000) % (2 ** 32)
        # type_mask = 7（忽略位置）；**不清 bit11(2048)** → 允许 yaw_rate
        self.send(mav_common.MAVLink_set_position_target_local_ned_message(
            boot_ms, 1, 1, mav_common.MAV_FRAME_LOCAL_NED, 7,
            0.0, 0.0, 0.0, vn, ve, vd, 0.0, 0.0, 0.0, yaw, yaw_rate))

    def pump(self, secs, speed=None, hb=True, yaw_rate=None):
        t_end = time.time() + secs
        while time.time() < t_end:
            if hb:
                self.send(mav_common.MAVLink_heartbeat_message(6, 8, 0, 0, 0, 3))
            if yaw_rate is not None:
                self.set_vel_w(0.0, 0.0, 0.0, self.yaw, yaw_rate)
            elif speed is not None:
                self.set_vel(speed * math.cos(self.yaw), speed * math.sin(self.yaw))
            self.drain()
            time.sleep(0.02)


# --------------------------------------------------------------- 录制
class Rec:
    """后台录制 Gazebo 话题到文件（行缓冲，避免丢尾巴）"""

    def __init__(self, outdir):
        os.makedirs(outdir, exist_ok=True)
        self.procs = []
        env = dict(os.environ, GZ_PARTITION=PARTITION)
        for topic, name in (("/world/airground/pose/info", "pose.txt"),
                            ("/airground/joint_state", "joint.txt")):
            path = os.path.join(outdir, name)
            f = open(path, "w")
            p = subprocess.Popen(["stdbuf", "-oL", "gz", "topic", "-e", "-t", topic],
                                 stdout=f, stderr=subprocess.DEVNULL, env=env)
            self.procs.append((p, f))
        time.sleep(1.0)

    def stop(self):
        for p, _ in self.procs:
            p.terminate()
        time.sleep(0.5)
        for p, f in self.procs:
            try:
                p.kill()
            except Exception:
                pass
            f.close()


# --------------------------------------------------------------- 解析
def parse_pose(path):
    """→ (t[], x[], y[], yaw[])  取 airground_0（= base_link）"""
    txt = open(path, errors="ignore").read()
    T, X, Y, YAW = [], [], [], []
    for ch in re.split(r"\nheader \{", "\n" + txt)[1:]:
        m = re.search(r"stamp\s*\{\s*sec:\s*(-?\d+)\s*nsec:\s*(-?\d+)", ch)
        pm = re.search(r'\npose \{\s*name:\s*"airground_0"(.*?)\n\}', ch, re.S)
        if not m or not pm:
            continue
        b = pm.group(1)

        def g(sec, key):
            s = re.search(sec + r"\s*\{(.*?)\}", b, re.S)
            if not s:
                return None
            mm = re.search(key + r":\s*(-?[\d.eE+\-]+)", s.group(1))
            return float(mm.group(1)) if mm else None

        x, y = g("position", "x"), g("position", "y")
        qx, qy, qz, qw = (g("orientation", k) for k in ("x", "y", "z", "w"))
        if x is None or y is None or qw is None:
            continue
        T.append(int(m.group(1)) + int(m.group(2)) * 1e-9)
        X.append(x)
        Y.append(y)
        YAW.append(math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
    return T, X, Y, YAW


def parse_joint(path):
    """→ (t[], {joint_name: [omega]})

    ⚠️ 不能用 "joint {...}" 的非贪婪匹配：块里先有 pose{...}，第一个 `\\n  }`
       是 pose 的结尾，会把 axis1 切掉（踩过）。
       改为在 name 之后找第一个 velocity——pose 里没有 velocity。"""
    txt = open(path, errors="ignore").read()
    T, W = [], {}
    for ch in re.split(r"\nheader \{", "\n" + txt)[1:]:
        m = re.search(r"stamp\s*\{\s*sec:\s*(-?\d+)\s*nsec:\s*(-?\d+)", ch)
        if not m:
            continue
        T.append(int(m.group(1)) + int(m.group(2)) * 1e-9)
        for jm in re.finditer(r'name:\s*"(joint\d+)"', ch):
            seg = ch[jm.end(): jm.end() + 800]
            vm = re.search(r"velocity:\s*(-?[\d.eE+\-]+)", seg)
            if vm:
                W.setdefault(jm.group(1), []).append(float(vm.group(1)))
    n = len(T)
    return T, {k: v for k, v in W.items() if len(v) == n}


def yaw_unwrap(y):
    out = [y[0]]
    for v in y[1:]:
        d = v - out[-1]
        while d > math.pi:
            d -= 2 * math.pi
        while d < -math.pi:
            d += 2 * math.pi
        out.append(out[-1] + d)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--v", type=float, default=0.3, help="直行段前向速度 m/s")
    ap.add_argument("--straight-s", type=float, default=8.0)
    ap.add_argument("--w", type=float, default=0.4, help="转向段偏航率 rad/s")
    ap.add_argument("--turn-s", type=float, default=5.0)
    ap.add_argument("--arm-deg", type=float, default=34.0)
    ap.add_argument("--gear-wait", type=float, default=1.8)
    ap.add_argument("--out", default="/tmp/ground_calib")
    args = ap.parse_args()

    link = LinkW()
    rec = None
    seg = {}

    def mark(name):
        seg[name] = time.time()

    try:
        t_wait = time.time()
        while time.time() - t_wait < 40.0:
            link.pump(0.2)
            if abs(link.z) < 1.0 and link.armed is not None:
                break
        else:
            print("SITL 40 s 内未就绪")
            return 1
        link.pump(0.5)
        print(f"就绪 z={link.z:.3f} yaw={math.degrees(link.yaw):.1f}°")

        # 解锁 → 摆臂 → 档位 → EXT1（顺序见 002-ground-speed 的说明）
        link.cmd(400, 1.0)
        link.pump(0.6)
        link.cmd(187, args.arm_deg / 26.0 - 1.0, 0, 0, 0, 0, 0, 1.0)
        link.pump(3.5)
        link.cmd(187, 1.0, 0, 0, 0, 0, 0, 2.0)
        link.pump(args.gear_wait)
        link.cmd(176, 1.0, PX4_CUSTOM_MAIN_AUTO, float(PX4_CUSTOM_SUB_EXTERNAL1))
        link.pump(0.4)
        print(f"custom_mode = 0x{(link.custom_mode or 0):08x}（期望 0x0b040000）")

        rec = Rec(args.out)
        mark("t0")
        link.pump(1.5, 0.0)                       # 静置建立基准

        print(f"\n=== 直行段：{args.v:.2f} m/s × {args.straight_s:.1f} s ===")
        mark("straight")
        link.pump(args.straight_s, args.v)
        mark("straight_end")
        link.pump(1.5, 0.0)

        for sign, tag in ((+1, "turn_pos"), (-1, "turn_neg")):
            print(f"=== 转向段：yaw_rate = {sign * args.w:+.2f} rad/s "
                  f"× {args.turn_s:.1f} s ===")
            mark(tag)
            link.pump(args.turn_s, 0.0, yaw_rate=sign * args.w)
            mark(tag + "_end")
            link.pump(1.5, 0.0)

        link.pump(1.0, 0.0)

    finally:
        link.cmd(400, 0.0)
        link.pump(0.8)
        if rec:
            rec.stop()

    t0 = seg.get("t0")
    if t0 is None:
        return 1

    tp, xp, yp, yawp = parse_pose(os.path.join(args.out, "pose.txt"))
    if not tp:
        print("❌ 没录到 pose")
        return 1
    off = tp[0] - t0
    yawu = yaw_unwrap(yawp)

    def idx(t):
        return min(range(len(tp)), key=lambda i: abs(tp[i] - (t + off)))

    print(f"\n录到 pose {len(tp)} 帧")

    # ---------------- a) 直行 ----------------
    a, b = seg["straight"], seg["straight_end"]
    ia, ib = idx(a), idx(b)
    dx, dy = xp[ib] - xp[ia], yp[ib] - yp[ia]
    dist = math.hypot(dx, dy)
    dt = b - a
    h0 = yawu[ia]
    yaw1 = yawu[ib]
    v_fwd = (dx * math.cos(h0) + dy * math.sin(h0)) / dt
    v_lat = (-dx * math.sin(h0) + dy * math.cos(h0)) / dt
    print(f"\n=== a) 直行标定（指令 {args.v:+.2f} m/s，{dt:.1f} s）===")
    print(f"  真值前向速度 : {v_fwd:+.3f} m/s   （误差 {v_fwd - args.v:+.3f}，"
          f"{100 * (v_fwd - args.v) / args.v:+.1f}%）")
    print(f"  真值侧向速度 : {v_lat:+.3f} m/s   （侧偏角 "
          f"{math.degrees(math.atan2(v_lat, abs(v_fwd))):+.2f}°）")
    print(f"  航向漂移     : {math.degrees(yaw1 - h0):+.2f}°")
    print(f"  行驶距离     : {dist:.2f} m")

    # ---------------- b) 转向 ----------------
    print("\n=== b) 转向标定 ===")
    print(f"{'段':>10}{'指令ω':>9}{'实测ω':>9}{'增益':>8}")
    gains = []
    for tag, sign in (("turn_pos", +1), ("turn_neg", -1)):
        a, b = seg[tag], seg[tag + "_end"]
        ia, ib = idx(a), idx(b)
        w_meas = (yawu[ib] - yawu[ia]) / (b - a)
        w_cmd = sign * args.w          # MAVLink yaw_rate 正 = 顺时针 = ENU 负
        gain = -w_meas / w_cmd if w_cmd else float("nan")   # 正号 = 方向对
        gains.append(gain)
        print(f"{tag:>10}{w_cmd:>9.3f}{w_meas:>9.3f}{gain:>8.3f}")
    ok = [g for g in gains if math.isfinite(g)]
    if ok:
        g = sum(ok) / len(ok)
        print("\n  增益 = −(实测ENU偏航率)/(指令偏航率)，正值表示方向正确")
        print(f"  平均增益 = {g:.3f}   → 打滑系数 skid ≈ {g:.2f}")
        print(f"  若要让指令 ω 等于实际 ω，前馈要乘 {1 / g:.2f}")
        if len(gains) == 2 and abs(gains[0] - gains[1]) > 0.1 * abs(g):
            print("  ⚠️ 正反向增益不一致 → 有轮子打滑或差速不对称")

    # ---------------- c) 轮式里程计 ----------------
    tj, wj = parse_joint(os.path.join(args.out, "joint.txt"))
    if tj and all(n in wj for n in SIDE9 + SIDE10):
        print("\n=== c) 轮式里程计（轮速积分 vs 真值）===")
        n = min([len(tj)] + [len(wj[nm]) for nm in SIDE9 + SIDE10])
        v9 = np.array([sum(wj[nm][i] for nm in SIDE9) / 2 * WHEEL_R for i in range(n)])
        v10 = np.array([sum(wj[nm][i] for nm in SIDE10) / 2 * WHEEL_R for i in range(n)])
        # 标定：直行段的比例 = 轮速→真速度；转向段的比例 = 轮速差→真偏航率
        a, b = seg["straight"], seg["straight_end"]
        msk = (np.array(tj) >= a + off) & (np.array(tj) <= b + off)
        vw = float(np.mean(0.5 * (v9[msk] + v10[msk]))) if msk.any() else float("nan")
        scale = v_fwd / vw if vw else float("nan")
        a, b = seg["turn_pos"], seg["turn_pos_end"]
        mtk = (np.array(tj) >= a + off) & (np.array(tj) <= b + off)
        ww = float(np.mean((v9[mtk] - v10[mtk]) / WHEEL_TRACK)) if mtk.any() else float("nan")
        ia, ib = idx(seg["turn_pos"]), idx(seg["turn_pos_end"])
        wt = (yawu[ib] - yawu[ia]) / (b - a)
        skid = wt / ww if ww else float("nan")
        print(f"  标定：轮速→真速度  scale = {scale:.3f}（打滑导致偏小）")
        print(f"        轮速差→真偏航率 skid = {skid:.3f}")

        xo = yo = psio = 0.0
        prev = tj[0]
        for i in range(n):
            d = tj[i] - prev
            prev = tj[i]
            if d <= 0 or d > 0.5:
                continue
            v = 0.5 * (v9[i] + v10[i]) * (scale if math.isfinite(scale) else 1.0)
            w = (v9[i] - v10[i]) / WHEEL_TRACK * (skid if math.isfinite(skid) else 1.0)
            psio += w * d
            xo += v * math.cos(psio) * d
            yo += v * math.sin(psio) * d
        i0 = idx(seg["t0"])
        i1 = min(idx(tj[-1] - off), len(tp) - 1)
        dxt, dyt = xp[i1] - xp[i0], yp[i1] - yp[i0]
        print(f"  里程计位移 : ({xo:+.2f}, {yo:+.2f}) m   航向 {math.degrees(psio):+.1f}°")
        print(f"  真值位移   : ({dxt:+.2f}, {dyt:+.2f}) m   航向 "
              f"{math.degrees(yawu[i1] - yawu[i0]):+.1f}°")
        err = math.hypot(xo - dxt, yo - dyt)
        ref = max(0.1, math.hypot(dxt, dyt))
        print(f"  位置漂移   : {err:.2f} m / {ref:.2f} m （{100 * err / ref:.0f}%）")
    else:
        print("\n⚠️ 没录到完整轮子关节，跳过里程计")

    print(f"\n录制文件在 {args.out}/")
    return 0


if __name__ == "__main__":
    sys.exit(main())
