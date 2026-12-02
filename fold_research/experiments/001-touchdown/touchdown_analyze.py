#!/usr/bin/env python3
"""
touchdown_analyze.py —— 把 Gazebo 录制 + PX4 日志合成一条时间轴

回答三个问题
------------
1. 两翼真的到 34° 了吗？（用 link9 / link10 的世界姿态反推，不看 ATDBG）
2. 谁先碰地？（最低轮缘间隙 vs 摆臂/机身最低点，几何判据）
3. 碰地前桨还在出力吗？轮缘法向接近速度是多少？

⚠️ 为什么不用 /world/<w>/contact
   Gazebo 的 server.config 虽加载了 gz-sim-contact-system，但本世界实测
   **没有 /world/airground/contact 话题**（没有 collision 配接触传感器）。
   所以“哪个部件先碰地”用几何最低点判据，属于代理指标，已在输出里标注。

⚠️ 轮缘法向接近速度的正确口径（用户指定）
   `-d(最低轮缘离地间隙)/dt`，天然包含折展与机身姿态变化。
   **不能**用 `机身垂直速度 × cos(折角)` —— 那忽略了折展运动和姿态角变化。

用法
----
    python3 touchdown_analyze.py /tmp/td_rec [-o td.png] [--px4-log /tmp/fold_sitl.log]
"""

import argparse
import json
import math
import os
import re

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "Noto Sans CJK SC",
                                   "WenQuanYi Zen Hei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

# ---- 几何常量（取自 model.sdf）----
WHEEL_LINKS = ["link5", "link6", "link7", "link8"]
WHEEL_R = 0.040
WHEEL_HALF_T = 0.017          # length 0.034 / 2
WHEEL_OFF = np.array([0.0, 0.0, -0.007])   # 圆柱中心在 link 系里的偏置

ARM_LINKS = {"link9": "servo_0", "link10": "servo_1"}
ARM_BOX = {"link9": (np.array([-0.0685, -0.0433, 0.0113]),
                     np.array([0.2634, 0.1215, 0.0707]) / 2.0),
           "link10": (np.array([-0.0685, 0.0434, 0.0112]),
                      np.array([0.2634, 0.1210, 0.0705]) / 2.0)}
BODY_BOX = (np.array([-0.0557, 0.0, 0.0422]),
            np.array([0.1611, 0.0695, 0.0844]) / 2.0)


# ---------------------------------------------------------------- 解析
def parse_pose(path):
    """返回 (t[], {name: (pos[], quat[])})，pos 在【模型系】，附模型世界位姿"""
    txt = open(path, errors="ignore").read()
    chunks = re.split(r"\nheader \{", "\n" + txt)[1:]
    ts, data = [], {}
    for ch in chunks:
        m = re.search(r"stamp\s*\{\s*sec:\s*(-?\d+)\s*nsec:\s*(-?\d+)", ch)
        if not m:
            continue
        t = int(m.group(1)) + int(m.group(2)) * 1e-9
        ts.append(t)
        body = ch[m.end():]
        for pm in re.finditer(r"\npose \{(.*?)\n\}", body, re.S):
            blk = pm.group(1)
            nm = re.search(r'name:\s*"([^"]+)"', blk)
            if not nm:
                continue
            name = nm.group(1)
            if name.endswith("_visual"):
                continue
            def g(sec, key, default):
                s = re.search(sec + r"\s*\{(.*?)\}", blk, re.S)
                if not s:
                    return default
                mm = re.search(key + r":\s*(-?[\d.eE+\-]+)", s.group(1))
                return float(mm.group(1)) if mm else default
            pos = np.array([g("position", "x", 0.0), g("position", "y", 0.0),
                            g("position", "z", 0.0)])
            quat = np.array([g("orientation", "x", 0.0), g("orientation", "y", 0.0),
                             g("orientation", "z", 0.0), g("orientation", "w", 1.0)])
            data.setdefault(name, []).append((pos, quat))
    n = min(len(v) for v in data.values()) if data else 0
    out = {k: (np.array([p for p, _ in v[:n]]), np.array([q for _, q in v[:n]]))
           for k, v in data.items()}
    return np.array(ts[:n]), out


def quat_to_R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_x_deg(q):
    """绕 X 轴的转角（度）—— 摆臂关节就是绕 X"""
    R = quat_to_R(q)
    return math.degrees(math.atan2(R[2, 1], R[1, 1]))


def cyl_lowest(c, R, r=WHEEL_R, half=WHEEL_HALF_T):
    """圆柱最低点的世界 z：c 为中心，R 为旋转矩阵，轴向 = R[:,2]"""
    n = R[:, 2]
    nz = abs(n[2])
    return c[2] - (r * math.sqrt(max(0.0, 1.0 - nz * nz)) + half * nz)


def box_lowest(c, R, half):
    return c[2] - float(np.abs(R[2, :]) @ half)


def parse_prop(path):
    """Actuators 消息。返回 (t[], v[4]) —— t 来自 header.stamp（仿真时间）。

    ⚠️ mux 是【事件驱动】发布（变化才发 + 100 ms 心跳），所以**绝不能**
       按消息数等比映射时间；必须用 header 戳。旧版本插件没写 header，
       此时返回 t=None 并调用方降级处理。
    """
    txt = open(path, errors="ignore").read()
    chunks = re.split(r"\nheader \{", "\n" + txt)[1:]
    ts, vals = [], []
    for ch in chunks:
        m = re.search(r"stamp\s*\{\s*sec:\s*(-?\d+)\s*nsec:\s*(-?\d+)", ch)
        vs = [float(x) for x in re.findall(r"^velocity:\s*(-?[\d.eE+\-]+)", ch, re.M)]
        if len(vs) < 4:
            continue
        ts.append((int(m.group(1)) + int(m.group(2)) * 1e-9) if m else None)
        vals.append(vs[:4])
    if not vals:
        # 兜底：旧插件没有 header，按“每 4 行 velocity”分组（时间轴不可信）
        raw = [float(x) for x in re.findall(r"^velocity:\s*(-?[\d.eE+\-]+)", txt, re.M)]
        g = [raw[i:i + 4] for i in range(0, len(raw) - 3, 4)]
        return None, np.array(g) if g else np.zeros((0, 4))
    return (np.array(ts) if all(x is not None for x in ts) else None), np.array(vals)


def parse_px4(path):
    """抓 phase 行与 ATDBG 的 arm= 字段"""
    phases, arms = [], []
    for ln in open(path, errors="ignore"):
        m = re.search(r"phase\s+(-?\d+)\s*->\s*(-?\d+)\s+at t=([\d.]+)\s*s\s+above=([\d.]+)", ln)
        if m:
            phases.append((int(m.group(1)), int(m.group(2)),
                           float(m.group(3)), float(m.group(4))))
        m = re.search(r"ATDBG .*jumps=(\d+) arm=(-?[\d.]+)", ln)
        if m:
            arms.append(float(m.group(2)))
    return phases, arms


def bin_median(t, v, edges):
    idx = np.digitize(t, edges) - 1
    out = np.full(len(edges) - 1, np.nan)
    for k in range(len(edges) - 1):
        sel = idx == k
        if sel.any():
            out[k] = np.median(v[sel])
    return out


def cmd_profile(t, total, T, acc_ratio=0.25, shape="trap"):
    """跟 fold_touchdown_test.fold_profile 保持一致的指令曲线（只用于叠加对比）"""
    if shape == "step" or T <= 0:
        return float(total)
    if shape == "ramp":
        return min(total, total * t / max(T, 1e-6))
    ta = max(1e-6, acc_ratio * T)
    if 2.0 * ta >= T:
        ta = T / 2.0
    vpk = total / (T - ta)
    a = vpk / ta
    if t <= 0.0:
        return 0.0
    if t >= T:
        return float(total)
    if t < ta:
        return 0.5 * a * t * t
    if t < T - ta:
        return 0.5 * a * ta * ta + vpk * (t - ta)
    tau = T - t
    return total - 0.5 * a * tau * tau


# ---------------------------------------------------------------- 主流程
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dir", help="录制目录（含 pose.txt / prop.txt / meta.json）")
    ap.add_argument("-o", "--out", default="td_timeline.png")
    ap.add_argument("--px4-log", default="")
    args = ap.parse_args()

    meta_path = os.path.join(args.dir, "meta.json")
    meta = json.load(open(meta_path)) if os.path.exists(meta_path) else {}

    t_raw, d = parse_pose(os.path.join(args.dir, "pose.txt"))
    t = t_raw - t_raw[0]
    print(f"pose 帧数 {len(t)}  时长 {t[-1]:.2f} s  频率 {len(t) / max(t[-1], 1e-9):.0f} Hz")

    body_p, body_q = d["airground_0"]
    n = len(t)

    # ---- 世界坐标下的各 link ----
    rim = {w: np.full(n, np.nan) for w in WHEEL_LINKS}
    arm_low = {a: np.full(n, np.nan) for a in ARM_LINKS}
    body_low = np.full(n, np.nan)
    arm_deg = {a: np.full(n, np.nan) for a in ARM_LINKS}

    for i in range(n):
        Rb = quat_to_R(body_q[i])
        pb = body_p[i]
        for a in ARM_LINKS:
            if a in d:
                pl, ql = d[a][0][i], d[a][1][i]
                Rl = quat_to_R(ql)
                arm_deg[a][i] = rot_x_deg(ql)      # link 相对模型系（base_link = I）
                c = pb + Rb @ (pl + ARM_BOX[a][0])
                arm_low[a][i] = box_lowest(c, Rb @ Rl, ARM_BOX[a][1])
        if "base_link" in d:
            pl, ql = d["base_link"][0][i], d["base_link"][1][i]
            c = pb + Rb @ (pl + BODY_BOX[0])
            body_low[i] = box_lowest(c, Rb @ quat_to_R(ql), BODY_BOX[1])
        for w in WHEEL_LINKS:
            if w in d:
                pl, ql = d[w][0][i], d[w][1][i]
                Rl = quat_to_R(ql)
                c = pb + Rb @ (pl + Rl @ WHEEL_OFF)
                rim[w][i] = cyl_lowest(c, Rb @ Rl)

    rim_min = np.nanmin(np.stack([rim[w] for w in WHEEL_LINKS]), axis=0)
    arm_min = np.nanmin(np.stack([arm_low[a] for a in ARM_LINKS]), axis=0)

    # ---- 平滑（0.05 s 滑窗）后求导 ----
    fs = len(t) / max(t[-1], 1e-9)
    k = max(1, int(fs * 0.05))
    kernel = np.ones(k) / k
    rim_s = np.convolve(rim_min, kernel, mode="same")
    # 卷积边缘会造出一个巨大的假尖峰，把纵轴压扁 —— 首尾各掐掉一个窗长
    if k > 1:
        rim_s[:k] = np.nan
        rim_s[-k:] = np.nan
    rim_rate = np.gradient(rim_s, t)

    # ---- 折展 ----
    print("\n" + "=" * 68)
    print("① 折展（用 link9 / link10 世界姿态反推，不是看 ATDBG）")
    print("=" * 68)
    for a, jn in ARM_LINKS.items():
        v = arm_deg[a]
        if np.all(np.isnan(v)):
            continue
        print(f"  {a} ({jn}) 起始 {v[0]:+6.1f}°  终止 {v[-1]:+6.1f}°  "
              f"最大 {np.nanmax(v):+6.1f}°  最小 {np.nanmin(v):+6.1f}°")
    if "t_fold" in meta and meta["t_fold"] is not None:
        t_fold = meta["t_fold"] - meta["t_rec0"]
        print(f"  折展指令 (脚本时钟)  ≈ t={t_fold:6.2f} s   目标 {meta['fold_deg']:.1f}°"
              f"   形状={meta.get('fold_shape', 'step')}"
              f"   总时长={meta.get('fold_s', 0):.2f} s")
        tgt = meta["fold_deg"]
        for a in ARM_LINKS:
            v = arm_deg[a]
            ok = np.abs(v - tgt) < 1.0
            if ok.any():
                i = int(np.argmax(ok))
                print(f"  {a} 首次进入 {tgt}±1°  t={t[i]:6.3f} s  "
                      f"用时 {t[i] - t_fold:+.3f} s")
        # 实测速率曲线 → 量化“慢-快-慢”
        v = np.abs(arm_deg["link9"])
        dt = np.diff(t)
        rate = np.diff(v) / dt
        win = (t[1:] >= t_fold) & (t[1:] <= t_fold + 1.5)
        if win.any():
            print(f"  实测角速率：峰值 {np.nanmax(np.abs(rate[win])):.0f} °/s    "
                  f"平均 {(v[np.argmax(t >= t_fold + 0.7)] - v[np.argmax(t >= t_fold)]) / 0.7:.0f} °/s")
        # 三段用时的粗判（速率 >20% 峰值算“快”）
        if win.sum() > 10:
            r = np.abs(rate[win])
            tt = t[1:][win]
            pk = np.nanmax(r)
            fast = r > 0.2 * pk
            if fast.any():
                i0 = int(np.argmax(fast))
                i1 = len(fast) - 1 - int(np.argmax(fast[::-1]))
                print(f"  速率包络：上升 {tt[i0] - t_fold:+.2f} s → 峰值段 "
                      f"{tt[i1] - tt[i0]:.2f} s → 收尾 {t_fold + meta.get('fold_s', 0.7) - tt[i1]:+.2f} s")
    else:
        print("  ⚠️ 本次没有发折展指令（--fold-deg < 0 或未到达 --fold-h）")

    # ---- 首次接触 ----
    CONTACT_EPS = 0.002
    below = rim_min <= CONTACT_EPS
    print("\n" + "=" * 68)
    print("② 首次接触（几何判据：最低轮缘间隙 ≤ 2 mm）")
    print("=" * 68)
    if not below.any():
        print("  ⚠️ 全程最低轮缘间隙 > 2 mm，未检测到接触")
        i_c = None
    else:
        i_c = int(np.argmax(below))
        t_c = t[i_c]
        print(f"  首次接触 t={t_c:.3f} s   最低轮缘间隙={rim_min[i_c] * 1000:+.1f} mm")
        # 哪个轮子最低
        cand = sorted(((rim[w][i_c], w) for w in WHEEL_LINKS))
        print(f"  最低的轮: " + ", ".join(f"{w}={z * 1000:+.1f}mm" for z, w in cand))
        print(f"  同时刻 摆臂最低={arm_min[i_c] * 1000:+.1f} mm   "
              f"机身最低={body_low[i_c] * 1000:+.1f} mm")
        who = min([(arm_min[i_c], "摆臂"), (body_low[i_c], "机身"),
                   (cand[0][0], "轮缘")])
        print(f"  ⇒ 几何上最低的是 **{who[1]}**（{who[0] * 1000:+.1f} mm）"
              f"{'  ← 符合“轮缘先碰地”' if who[1] == '轮缘' else '  ← 与“轮缘先碰地”不符'}")

        # 轮缘法向接近速度：接触前 60 ms 的线性拟合斜率
        win = (t >= t_c - 0.060) & (t <= t_c + 0.005)
        if win.sum() >= 3:
            a_, b_ = np.polyfit(t[win], rim_min[win], 1)
            print(f"  轮缘法向接近速度 = {-a_:.3f} m/s   "
                  f"({'-d(最低轮缘间隙)/dt' if True else ''}, 接触前 60 ms 拟合)")
        else:
            print(f"  轮缘法向接近速度 = {-rim_rate[i_c]:.3f} m/s（单点差分）")

    # ---- 桨 ----
    print("\n" + "=" * 68)
    print("③ 桨出力与轮速")
    print("=" * 68)
    t_prop, prop = parse_prop(os.path.join(args.dir, "prop.txt"))
    if len(prop):
        pmax = prop.max(axis=1)
        peak = pmax.max()
        print(f"  prop_speed 共 {len(prop)} 条，峰值 {peak:.1f}")
        if peak > 1e-6:
            thr = 0.10 * peak
            hi = pmax > thr
            if hi.any() and (~hi).any() and t_prop is not None:
                i_cut = int(np.max(np.where(hi)[0]))
                t_cut = t_prop[i_cut] - t_raw[0]
                print(f"  桨指令最后一次高于 10% 峰值：仿真 t={t_cut:+.3f} s")
                if i_c is not None:
                    lag = t_cut - t[i_c]
                    print(f"  ⇒ 桨掉零比首次接触【{lag * 1000:+.0f} ms】"
                          f"（{'晚' if lag > 0 else '早'}于接触）")
                    sel = (t_prop - t_raw[0] >= t[i_c] - 0.20) & \
                          (t_prop - t_raw[0] <= t[i_c])
                    if sel.any():
                        print(f"     接触前 0.2 s 内桨指令最小值 = {pmax[sel].min():.1f}"
                              f"（峰值 {peak:.1f} 的 {100 * pmax[sel].min() / peak:.0f}%）")
            elif hi.all():
                print("  桨指令全程高于 10% 峰值")
            else:
                print("  桨指令全程低于 10% 峰值")
            if t_prop is None:
                print("  ⚠️ prop 消息没有 header 戳（旧版 mux 插件）——无法定位桨掉零时刻。"
                      "请重新构建 airground_mux 后再跑。")
        else:
            print("  桨指令全程为 0（本段没有桨出力）")

    # ---- ATDBG arm 核对（静态比较，落地后不随时间变） ----
    if args.px4_log and os.path.exists(args.px4_log):
        phases, arms = parse_px4(args.px4_log)
        print("\n" + "=" * 68)
        print("④ PX4 侧交叉核对")
        print("=" * 68)
        if phases:
            base = meta.get("t_switch")
            # phase 行里的 t 是“进入 ext2 后”的相对秒数；
            # 换算到录制时间轴： t_pose = (t_switch - t_rec0) + t_phase
            # ⚠️ 同时把【模块自己的 above】和【真值轮缘间隙】并排列出来 ——
            #    这两者的差就是折展导致的构型偏移，是判断 AT_CUT_H 实际含义的依据。
            for a, b, tt, ab in phases:
                if base is not None and i_c is not None:
                    tp = (base - meta["t_rec0"]) + tt
                    j = int(np.argmin(np.abs(t - tp)))
                    truth = rim_min[j]
                    off = ab - truth
                    print(f"  phase {a} -> {b}  at t={tt:.3f} s   录制轴 {tp:6.2f} s")
                    print(f"      模块 above={ab:.3f} m   真值轮缘={truth:+.3f} m   "
                          f"偏移={off:+.3f} m   距首次接触 {(t[i_c] - tp) * 1000:+.0f} ms")
                else:
                    print(f"  phase {a} -> {b}  at t={tt:.3f} s  above={ab:.3f} m")
        else:
            print("  日志里没有 phase 行")
        if arms:
            measured = np.nanmean([arm_deg[a][-1] for a in ARM_LINKS])
            print(f"  ATDBG arm 最后值 = {arms[-1]:+.2f}°   "
                  f"关节实测最后值 = {measured:+.2f}°   "
                  f"差 {arms[-1] - measured:+.2f}°")
            if abs(arms[-1] - measured) > 3.0:
                print("  ⚠️ 二者不一致 → ATDBG 的 arm 字段不可信（诊断通路问题）")
        # 构型高度差：落地后机身 z vs 摆臂 0° 站立时的 0.021 m（几何标定值）
        z_land = body_p[-1][2]
        print(f"  Gazebo 机身 z：落地后={z_land:+.4f} m   "
              f"摆臂 0° 站立≈+0.0210 m（几何标定）")
        print(f"  ⇒ 34° 构型把机身抬高约 {z_land - 0.0210:+.4f} m —— 模块的 `above` "
              f"若在飞行中刷新过地面参考，就会带上这个量级的偏差")

    # ---- 绘图 ----
    fig, ax = plt.subplots(4, 1, figsize=(12, 11), sharex=True)

    for a in ARM_LINKS:
        ax[0].plot(t, arm_deg[a], lw=1.6, label=f"{a} ({ARM_LINKS[a]}) 实测")
    if meta.get("fold_deg", -1) >= 0:
        ax[0].axhline(meta["fold_deg"], color="k", ls="--", lw=1,
                      label=f"目标 {meta['fold_deg']:.0f}°")
        if meta.get("t_fold") is not None:
            tf = meta["t_fold"] - meta["t_rec0"]
            ax[0].axvline(tf, color="C3", ls=":", lw=1.2, label="发摆臂指令")
            if meta.get("fold_shape") in ("trap", "ramp"):
                T = meta.get("fold_s", 0.7)
                tt = np.linspace(0, T, 200)
                cmd = [cmd_profile(x, meta["fold_deg"], T,
                                   meta.get("fold_acc", 0.25), meta["fold_shape"])
                       for x in tt]
                ax[0].plot(tf + tt, cmd, "k-", lw=1.4,
                           label=f"指令曲线（{meta['fold_shape']}）")
    ax[0].set_ylabel("摆臂角 / °")
    ax[0].grid(alpha=0.3)
    ax[0].legend(fontsize=8, loc="best")

    ax[1].plot(t, rim_min * 1000, "C0", lw=1.6, label="最低轮缘间隙")
    ax[1].plot(t, arm_min * 1000, "C1", lw=1.0, label="摆臂最低点")
    ax[1].plot(t, body_low * 1000, "C4", lw=1.0, label="机身最低点")
    ax[1].axhline(0, color="k", lw=0.8)
    if i_c is not None:
        ax[1].axvline(t[i_c], color="C3", ls="--", lw=1.2, label=f"首次接触 {t[i_c]:.2f}s")
    ax[1].set_ylabel("离地高度 / mm")
    ax[1].grid(alpha=0.3)
    ax[1].legend(fontsize=8, loc="best")

    ax[2].plot(t, rim_rate, "C0", lw=1.4)
    ax[2].axhline(0, color="k", lw=0.8)
    if i_c is not None:
        ax[2].axvline(t[i_c], color="C3", ls="--", lw=1.2)
        ax[2].plot([t[i_c]], [rim_rate[i_c]], "C3", "o")
    ax[2].set_ylabel("d(轮缘间隙)/dt  m/s")
    ax[2].grid(alpha=0.3)

    if len(prop):
        if t_prop is not None:
            tp = t_prop - t_raw[0]
            ax[3].plot(tp, prop.max(axis=1), "C2", lw=1.0)
        else:
            ax[3].plot(np.linspace(t[0], t[-1], len(prop)), prop.max(axis=1),
                       "C2", lw=1.0, ls=":")
            ax[3].set_title("prop 无 header 戳 → 横轴不可信", fontsize=9)
        if i_c is not None:
            ax[3].axvline(t[i_c], color="C3", ls="--", lw=1.2)
        ax[3].set_ylabel("桨指令 max")
    ax[3].set_xlabel("t / s  （录制起点 = 0）")
    ax[3].grid(alpha=0.3)

    fig.suptitle("带速触地时间轴：折展 / 轮缘间隙 / 接近速度 / 桨指令", fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(args.out, dpi=130)
    print(f"\n已保存 {args.out}")


if __name__ == "__main__":
    main()
