#!/usr/bin/env python3
"""touchdown_speed.py —— 从 Gazebo 真值流测量首次轮地接触时的机体速度

设计要点（为什么要这样做，而不是直接读 EKF 或指令）：
  · PX4 的 EKF 在折展后高度不可信（land_detected 误判会刷新 _z_ground，
    实测出现过 above 在 82 ms 内掉 0.24 m、vd=3.7 m/s 的物理不可能读数）。
  · 指令速度（cmd_vd）只是"想要多少"，实测法向速度可以达到指令的 4~5 倍
    （2026-12-05/06 两次实测：指令 −0.084 → 实测 −0.392 / −0.434）。
  · 所以触地速度必须从 **Gazebo pose/info 真值** 差分得到。

输入：
  pose.txt      `gz topic -e -t /world/<w>/pose/info` 的原始文本流
                （由 run_009_x3.sh 在每轮开始时启动）
输出：
  逐帧表 + 首次接触前后若干帧的速度，以及接触后 0.5 s 的前向速度

首次接触判据：
  rim_min <= 0.02 m
  rim_min 用与 001/Recorder.latest() 完全相同的几何公式：
    最低轮缘 z = 轮心 z − (r·sqrt(1−nz²) + 0.017·nz)，r=0.040 轮半径
  这样与 004/001 的 above 口径一致，跨实验可比。

用法：
  python3 touchdown_speed.py <pose.txt> [--hz 1000]
"""
import argparse
import math
import re
import sys

import numpy as np

WHEEL_R = 0.040      # 轮半径（model.sdf link5~8 <radius>0.040）
HUB_HALF = 0.017     # 轮毂半高（同 001 的 rim 公式）
CONTACT_RIM = 0.02   # 首次接触门限 m
WHEELS = ("link5", "link6", "link7", "link8")


def q2R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def parse_poses(path):
    """按 'header {' 切块，返回 [(t_sim, body_p, body_q, {link: (p,q)})]。"""
    buf = open(path, "rb").read().decode("utf-8", "ignore")
    frames = []
    for raw in buf.split("header {")[1:]:
        m = re.search(r"stamp\s*\{\s*sec:\s*(-?\d+)\s*nsec:\s*(-?\d+)", raw)
        if not m:
            continue
        t = int(m.group(1)) + int(m.group(2)) * 1e-9
        poses = {}
        for pm in re.finditer(r"\npose \{(.*?)\n\}", raw, re.S):
            blk = pm.group(1)
            nm = re.search(r'name:\s*"([^"]+)"', blk)
            if not nm or nm.group(1).endswith("_visual"):
                continue

            def gv(sec, key, dflt):
                s = re.search(sec + r"\s*\{(.*?)\}", blk, re.S)
                if not s:
                    return dflt
                mm = re.search(key + r":\s*(-?[\d.eE+\-]+)", s.group(1))
                return float(mm.group(1)) if mm else dflt

            p = np.array([gv("position", "x", 0.0), gv("position", "y", 0.0),
                          gv("position", "z", 0.0)])
            q = np.array([gv("orientation", "x", 0.0), gv("orientation", "y", 0.0),
                          gv("orientation", "z", 0.0), gv("orientation", "w", 1.0)])
            poses[nm.group(1)] = (p, q)
        # 只保留含模型整体位姿的完整帧
        body = None
        for k in poses:
            if k.startswith("airground"):
                body = k
                break
        if body is None:
            continue
        frames.append((t, poses[body][0], poses[body][1], poses))
    return frames


def rim_min(body_p, body_q, poses):
    Rb = q2R(body_q)
    rim = []
    for w in WHEELS:
        if w not in poses:
            continue
        pl, ql = poses[w]
        Rl = q2R(ql)
        c = body_p + Rb @ (pl + Rl @ np.array([0.0, 0.0, -0.007]))
        nz = abs((Rb @ Rl)[:, 2][2])
        rim.append(c[2] - (WHEEL_R * math.sqrt(max(0.0, 1.0 - nz * nz))
                           + HUB_HALF * nz))
    return min(rim) if rim else float("nan")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("pose")
    ap.add_argument("--contact-rim", type=float, default=CONTACT_RIM)
    ap.add_argument("--lookback", type=int, default=3,
                    help="取接触前第几帧算触地速度（默认倒数第 3 帧，避开插值毛刺）")
    a = ap.parse_args()

    fr = parse_poses(a.pose)
    if len(fr) < 20:
        print("✘ 帧数不足：%d（检查 pose 流是否真的录到）" % len(fr))
        return 1

    t = np.array([f[0] for f in fr])
    P = np.array([f[1] for f in fr])
    rim = np.array([rim_min(f[1], f[2], f[3]) for f in fr])

    # 去掉时间未推进的重复帧（gz 偶尔重发同一 stamp）
    keep = np.concatenate([[True], np.diff(t) > 1e-9])
    t, P, rim = t[keep], P[keep], rim[keep]
    if len(t) < 20:
        print("✘ 去重后帧数不足")
        return 1

    # 真值速度：中心差分（比前向差分少半帧延迟）
    V = np.full_like(P, np.nan)
    V[1:-1] = (P[2:] - P[:-2]) / (t[2:] - t[:-2])[:, None]
    V[0], V[-1] = V[1], V[-2]

    # 首次接触
    # ⚠️ 必须先越过离地最高点再判接触：pose 流从 Gazebo 启动就开始录，
    # 起飞前机器人本来就站在地上（rim_min≈0），直接取"第一次 rim<=0.02"
    # 会命中起飞前那一帧（实测踩坑：仿真 t=3.315 s 被判为触地，
    # 而真实触地在仿真 t≈15 s，算出的水平速度 0.000 m/s 完全错误）。
    apex = int(np.nanargmax(rim)) if np.any(np.isfinite(rim)) else 0
    idx = np.arange(len(rim))
    hit = np.where(np.isfinite(rim) & (rim <= a.contact_rim) & (idx > apex))[0]
    if not len(hit):
        print("✘ 未检出轮地接触（rim_min 最小 %.3f m > %.2f）"
              % (np.nanmin(rim), a.contact_rim))
        return 2
    i = int(hit[0])

    # 接触前 lookback 帧（"接触前最后一帧"更贴近真实触地速度；
    # 取倒数第 k 帧是为了避开个别帧的数值毛刺）
    j = max(0, i - a.lookback)
    v_pre = V[j]
    vh_pre = float(np.hypot(v_pre[0], v_pre[1]))
    vz_pre = float(v_pre[2])

    # 接触后 0.5 s 的前向速度（沿接触前水平速度方向投影）
    tgt = t[i] + 0.5
    k = int(np.argmin(np.abs(t - tgt)))
    dir_h = v_pre[:2] / (vh_pre + 1e-9)
    v_post_along = float(np.dot(V[k][:2], dir_h)) if np.all(np.isfinite(V[k])) else float("nan")

    print("════ 触地速度（Gazebo 真值）════")
    print("  帧数 %d   仿真时长 %.2f ~ %.2f s   平均 %.1f Hz"
          % (len(t), t[0], t[-1], len(t) / max(1e-9, t[-1] - t[0])))
    print("  首次接触  t=%.3f s   rim_min=%.4f m   body_z=%.4f m"
          % (t[i], rim[i], P[i][2]))
    print("  取接触前第 %d 帧（t=%.3f s，距接触 %.1f ms）"
          % (a.lookback, t[j], 1000 * (t[i] - t[j])))
    print("  ────────────────────────────────────")
    print("  水平速度   %.3f m/s      ← 目标 0.36" % vh_pre)
    print("  法向速度   %+.3f m/s     ← 目标 -0.08（向下为负）" % vz_pre)
    print("  接触后 %.2f s 前向速度 %.3f m/s" % (0.5, v_post_along))
    print()
    print("  接触前后逐帧：")
    print("     %8s %8s %8s %8s %8s %8s" % ("t", "rim", "z", "vx", "vy", "vz"))
    for m in range(max(0, i - 4), min(len(t), i + 6)):
        mark = " ←接触" if m == i else ""
        print("     %8.3f %8.4f %8.4f %+8.3f %+8.3f %+8.3f%s"
              % (t[m], rim[m], P[m][2], V[m][0], V[m][1], V[m][2], mark))

    print()
    print("RESULT h=%.3f vz=%+.3f post=%.3f t_touch=%.3f"
          % (vh_pre, vz_pre, v_post_along, t[i]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
