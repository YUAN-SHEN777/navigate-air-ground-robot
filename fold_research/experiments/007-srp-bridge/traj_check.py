#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
traj_check.py —— 轨迹离线验收判据（007 实验的"过与不过"）

判据（默认容差来自 config.json，任何一条不过就判失败）：

  ① 时间自洽      每段 duration > 0；Σduration == 总时长
  ② 位置/速度连续  相邻段边界跳变 ≈ 0
  ③ 加速度连续    相邻段边界加速度跳变 ≈ 0（PX4 要喂加速度前馈，这条必须成立）
  ④ 系数合法      系数个数 >= dimensions×6；位置/速度/加速度可求值且有限
  ⑤ 坐标方向      ENU→NED：东→e、北→n、上→−d
  ⑥ 目标匹配      维数符合期望（地面 2 / 空中 3）、段模式符合期望
  ⑦ 地面高度      地面段 fixed_z 应为 odom 机体原点离地高度，不是 0
  ⑧ 障碍余隙      穿越障碍 XY 投影范围时，与障碍表面留有余隙

外加一条"提醒"（不判失败）：`land_at_goal=True` 时终点速度为 0，
与"带速触地"设计冲突，需在桥接末段自行追加。

独立用法（调试用；正常请走 run.py）：
    python3 traj_check.py traj.yaml
    python3 traj_check.py traj.yaml --csv out.csv --json out.json
    python3 traj_check.py --selftest
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from trajectory import AIR, GROUND, MODE_NAME, Piece, Trajectory  # noqa: E402

# 独立运行时的默认容差（run.py 会用 config.json 覆盖）
TOL_POS = 1e-3      # 段间位置跳变 (m)
TOL_VEL = 1e-2      # 段间速度跳变 (m/s)
TOL_ACC = 5e-2      # 段间加速度跳变 (m/s²)
TOL_TIME = 1e-3     # 时间自洽 (s)


# ------------------------------------------------------------------ 结果容器
class Check:
    def __init__(self):
        self.items = []      # (ok, 名称, 详情)
        self.notes = []      # 只提醒、不判失败

    def add(self, ok, name, detail=""):
        self.items.append((bool(ok), name, detail))
        return bool(ok)

    def note(self, text):
        self.notes.append(text)

    @property
    def ok(self) -> bool:
        return all(ok for ok, _, _ in self.items)

    def to_dict(self) -> dict:
        return {
            "ok": self.ok,
            "items": [{"ok": ok, "name": n, "detail": d} for ok, n, d in self.items],
            "notes": list(self.notes),
        }

    def report(self) -> bool:
        print_report(self.to_dict())
        return self.ok


def print_report(res: dict):
    print("\n" + "=" * 78)
    print("离线验收判据")
    print("=" * 78)
    for it in res["items"]:
        print(f"  {'✅' if it['ok'] else '❌'} {it['name']:<24}{it['detail']}")
    print("-" * 78)
    print(f"  {'✅ 全部通过' if res['ok'] else '❌ 有未通过项'}")
    if res.get("notes"):
        print("-" * 78)
        for n in res["notes"]:
            print(f"  ⚠️ {n}")


# ------------------------------------------------------------------ 判据
def check_time(traj: Trajectory, c: Check, tol_time: float = TOL_TIME):
    bad = [i for i, p in enumerate(traj.pieces) if p.duration <= 0.0]
    c.add(not bad, "① 段时长 > 0",
          f"{len(traj.pieces)} 段，总时长 {traj.total_duration:.3f} s"
          + (f"（第 {bad} 段非正）" if bad else ""))

    b = traj.boundaries()
    c.add(abs(b[-1] - traj.total_duration) < tol_time, "① 累计时长自洽",
          f"boundaries[-1]={b[-1]:.6f} vs total={traj.total_duration:.6f}")


def check_continuity(traj: Trajectory, c: Check,
                     tol_pos: float = TOL_POS, tol_vel: float = TOL_VEL):
    if len(traj.pieces) < 2:
        c.add(True, "② 位置连续", "只有 1 段，无需检查")
        c.add(True, "② 速度连续", "只有 1 段，无需检查")
        return
    wp = (0.0, None)
    wv = (0.0, None)
    for i in range(len(traj.pieces) - 1):
        a, b = traj.pieces[i], traj.pieces[i + 1]
        dp = float(np.linalg.norm(a.position(a.duration) - b.position(0.0)))
        dv = float(np.linalg.norm(a.velocity(a.duration) - b.velocity(0.0)))
        if dp > wp[0]:
            wp = (dp, i)
        if dv > wv[0]:
            wv = (dv, i)
    loc = (lambda x: f"（第 {x}→{x + 1} 段）" if x is not None else "")
    c.add(wp[0] < tol_pos, "② 位置连续",
          f"最大跳变 {wp[0] * 1000:.2f} mm{loc(wp[1])}，容差 {tol_pos * 1000:.0f} mm")
    c.add(wv[0] < tol_vel, "② 速度连续",
          f"最大跳变 {wv[0] * 1000:.2f} mm/s{loc(wv[1])}，容差 {tol_vel * 1000:.0f} mm/s")


def check_accel_continuity(traj: Trajectory, c: Check, tol_acc: float = TOL_ACC):
    """加速度连续 —— PX4 Offboard 要用加速度前馈，边界跳变会造成姿态猛甩"""
    if len(traj.pieces) < 2:
        c.add(True, "③ 加速度连续", "只有 1 段，无需检查")
        return
    worst = (0.0, None)
    for i in range(len(traj.pieces) - 1):
        a, b = traj.pieces[i], traj.pieces[i + 1]
        da = float(np.linalg.norm(a.acceleration(a.duration) - b.acceleration(0.0)))
        if da > worst[0]:
            worst = (da, i)
    loc = f"（第 {worst[1]}→{worst[1] + 1} 段）" if worst[1] is not None else ""
    c.add(worst[0] < tol_acc, "③ 加速度连续",
          f"最大跳变 {worst[0] * 1000:.3f} mm/s²{loc}，容差 {tol_acc * 1000:.0f} mm/s²")


def check_coeffs(traj: Trajectory, c: Check):
    problems = []
    for i, p in enumerate(traj.pieces):
        if p.dimensions not in (2, 3):
            problems.append(f"段{i} dimensions={p.dimensions}")
            continue
        if len(p.coeffs) < p.dimensions * 6:
            problems.append(f"段{i} 系数 {len(p.coeffs)}<{p.dimensions * 6}")
            continue
        for t in (0.0, p.duration * 0.5, p.duration):
            for fn in (p.position, p.velocity, p.acceleration):
                if not np.all(np.isfinite(fn(t))):
                    problems.append(f"段{i} t={t:.2f} 出现非有限值")
                    break
    c.add(not problems, "④ 系数合法/可求值",
          "全部段可求位置/速度/加速度" if not problems else "；".join(problems[:3]))


def check_frame(c: Check):
    """ENU→NED 符号：东→e、北→n、上→−d。写反了整条轨迹会镜像，很难查。"""
    cases = [((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), "东"),
             ((0.0, 1.0, 0.0), (1.0, 0.0, 0.0), "北"),
             ((0.0, 0.0, 1.0), (0.0, 0.0, -1.0), "上")]
    bad = []
    for enu, want, desc in cases:
        got = tuple(float(x) for x in Trajectory.enu_to_ned(np.array(enu)))
        if got != want:
            bad.append(f"{desc}: 得到 {got}，应为 {want}")
    c.add(not bad, "⑤ ENU→NED 符号",
          "东→e / 北→n / 上→−d 全部正确" if not bad else "；".join(bad))


def check_goal_match(traj: Trajectory, c: Check, expect_goal: dict | None):
    """期望维数/模式。地面目标必须全是 2 维 GROUND，空中目标全是 3 维 AIR。"""
    if not expect_goal:
        c.add(True, "⑥ 目标匹配", "未指定期望，跳过")
        return
    want_dims = expect_goal.get("expect_dimensions")
    want_modes = expect_goal.get("expect_modes")
    dims = sorted({p.dimensions for p in traj.pieces})
    modes = sorted({p.mode for p in traj.pieces})

    ok = True
    detail = []
    if want_dims is not None:
        if dims != [int(want_dims)]:
            ok = False
        detail.append(f"维数 {dims}（期望 [{int(want_dims)}]）")
    if want_modes is not None:
        if modes != sorted(int(m) for m in want_modes):
            ok = False
        detail.append("模式 " + "/".join(MODE_NAME.get(m, str(m)) for m in modes))
    c.add(ok, "⑥ 目标匹配", "，".join(detail))


def check_ground_height(traj: Trajectory, c: Check,
                        expect_z: float = 0.095, tol_z: float = 0.02):
    """地面段 fixed_z 应为 odom 机体原点离地高度（实测 0.095），不是 0。

    搞错了桥接会凭空差 ~9.5 cm，而且很难在事后发现。
    """
    gz = [p.fixed_z for p in traj.pieces if p.dimensions == 2]
    if not gz:
        c.add(True, "⑦ 地面高度 fixed_z", "无地面段（纯空中轨迹），跳过")
        return
    lo, hi = min(gz), max(gz)
    ok = abs(lo - expect_z) <= tol_z and abs(hi - expect_z) <= tol_z
    c.add(ok, "⑦ 地面高度 fixed_z",
          f"fixed_z ∈ [{lo:.4f}, {hi:.4f}] m（期望 {expect_z}±{tol_z}）"
          + ("" if ok else "  ← 桥接会因此产生恒定高度偏差"))


def check_clearance(traj: Trajectory, c: Check, scene: dict | None, dt: float = 0.01):
    """穿越障碍 XY 投影范围时与障碍表面的余隙。

    对每个采样点算「到障碍 z 区间的距离」：
      z > z1 → z - z1；z < z0 → z0 - z；z ∈ [z0,z1] → 负值（穿模）
    这样上面飞越（中央长墙）和下面钻过（悬空梁）都能统一处理。
    """
    if not scene or not scene.get("obstacles"):
        c.add(True, "⑧ 障碍余隙", "未配置场景，跳过")
        return
    need = float(scene.get("wall_clearance_min_m", 0.05))
    p = traj.sample(dt)["p_enu"]
    worst = (1e9, None, 0.0)
    for ob in scene["obstacles"]:
        m = ((p[:, 0] >= ob["x0"]) & (p[:, 0] <= ob["x1"]) &
             (p[:, 1] >= ob["y0"]) & (p[:, 1] <= ob["y1"]))
        if not m.any():
            continue
        z = p[m, 2]
        gap = np.maximum(z - ob["z1"], ob["z0"] - z)
        k = int(np.argmin(gap))
        if float(gap[k]) < worst[0]:
            worst = (float(gap[k]), ob["name"], float(z[k]))
    if worst[1] is None:
        c.add(True, "⑧ 障碍余隙", "轨迹未进入任何障碍的 XY 投影范围")
        return
    ok = worst[0] >= need
    c.add(ok, "⑧ 障碍余隙",
          f"最小余隙 {worst[0]:+.3f} m（{worst[1]} 处 z={worst[2]:.3f} m），"
          f"要求 ≥ {need:.2f} m")


def summarize_ends(traj: Trajectory) -> dict:
    """边界条件摘要：起终点速度 + 模式切换点，供 PX4 对接判断"""
    def snap(t):
        p, v = traj.position(t), traj.velocity(t)
        return {"enu": [round(float(x), 4) for x in p],
                "vel_enu": [round(float(x), 4) for x in v],
                "speed_mps": round(float(np.linalg.norm(v)), 4)}

    out = {"start": snap(0.0), "end": snap(traj.total_duration), "mode_switches": []}
    b = traj.boundaries()
    for i in range(len(traj.pieces) - 1):
        if traj.pieces[i].mode != traj.pieces[i + 1].mode:
            out["mode_switches"].append({
                "at_s": round(b[i + 1], 4),
                "from": MODE_NAME.get(traj.pieces[i].mode),
                "to": MODE_NAME.get(traj.pieces[i + 1].mode),
                "speed_mps": round(float(np.linalg.norm(traj.velocity(b[i + 1]))), 4),
                "height_m": round(float(traj.position(b[i + 1])[2]), 4),
            })
    return out


def run_checks(traj: Trajectory, *, tol_pos=TOL_POS, tol_vel=TOL_VEL,
               tol_time=TOL_TIME, tol_acc=TOL_ACC,
               expect_goal=None, scene=None, end_speed_tol=0.02,
               ground_fixed_z=0.095, ground_fixed_z_tol=0.02) -> dict:
    """跑全部判据，返回可直接 json.dump 的 dict。"""
    c = Check()
    check_time(traj, c, tol_time)
    check_continuity(traj, c, tol_pos, tol_vel)
    check_accel_continuity(traj, c, tol_acc)
    check_coeffs(traj, c)
    check_frame(c)
    check_goal_match(traj, c, expect_goal)
    check_ground_height(traj, c, ground_fixed_z, ground_fixed_z_tol)
    check_clearance(traj, c, scene)

    ends = summarize_ends(traj)
    # 只提醒不判失败：SRP 轨迹终点速度恒为 0，与"带速触地"设计冲突
    if traj.land_at_goal and ends["end"]["speed_mps"] <= end_speed_tol:
        c.note(f"land_at_goal=True 且终点速度 {ends['end']['speed_mps']:.3f} m/s ≈ 0："
               f"SRP 默认终点速度为零，带速接地需由桥接末段自行追加")

    s = traj.sample(0.005)
    acc = np.linalg.norm(s["acc_enu"], axis=1)
    v = s["v_enu"]

    res = c.to_dict()
    res["trajectory"] = {
        "plan_id": traj.plan_id,
        "frame_id": traj.frame_id,
        "selection_reason": traj.selection_reason,
        "land_at_goal": traj.land_at_goal,
        "goal_yaw_deg": round(float(np.degrees(traj.goal_yaw)), 3),
        "n_pieces": len(traj.pieces),
        "duration_s": round(float(traj.total_duration), 6),
        "dimensions": sorted({p.dimensions for p in traj.pieces}),
        "modes": sorted({p.mode for p in traj.pieces}),
    }
    res["boundaries"] = ends
    res["metrics"] = {
        "max_acc_mps2": round(float(acc.max()), 4),
        "equiv_tilt_deg": round(float(np.degrees(np.arctan(acc.max() / 9.81))), 3),
        "max_speed_mps": round(float(np.linalg.norm(v, axis=1).max()), 4),
        "max_height_m": round(float(s["p_enu"][:, 2].max()), 4),
    }
    return res


# ------------------------------------------------------------------ 导出
def write_csv(traj: Trajectory, path: str, dt: float):
    s = traj.sample(dt)
    with open(path, "w", encoding="utf-8") as f:
        f.write("t,pn,pe,pd,vn,ve,vd\n")
        for i, t in enumerate(s["t"]):
            p, v = s["p_ned"][i], s["v_ned"][i]
            f.write(f"{t:.4f},{p[0]:.6f},{p[1]:.6f},{p[2]:.6f},"
                    f"{v[0]:.6f},{v[1]:.6f},{v[2]:.6f}\n")
    print(f"\nNED 采样已写出 {path}（{len(s['t'])} 帧，dt={dt} s）")


# ------------------------------------------------------------------ 自测
def _lin(c0, c1=0.0):
    """一元五次系数：[c0, c1, 0, 0, 0, 0]，即 p(t) = c0 + c1*t"""
    return [c0, c1, 0.0, 0.0, 0.0, 0.0]


def selftest(tol_pos=TOL_POS, tol_vel=TOL_VEL, tol_time=TOL_TIME) -> bool:
    """用合成轨迹验证检查器本身：连续的要过、故意断开的要被抓到。

    夹具说明（这里踩过坑）：空中段必须真正接上地面段的终点——位置和速度都接上，
    否则会出现凭空跳变，导致"该通过时不通过"，那是夹具 bug 不是检查器 bug。
      地面段 t∈[0,2]  p = 0.0 + 0.5t  → 终点 1.0, v=0.5
      空中段 t∈[0,2]  p = 1.0 + 0.5t  → 起点 1.0, v=0.5
    """
    def make(broken: bool) -> Trajectory:
        g = Piece(mode=GROUND, dimensions=2, duration=2.0, fixed_z=0.0,
                  coeffs=_lin(0.0, 0.5) + _lin(0.0))
        x0 = 5.0 if broken else 1.0
        a = Piece(mode=AIR, dimensions=3, duration=2.0, fixed_z=0.0,
                  coeffs=_lin(x0, 0.5) + _lin(0.0) + _lin(0.0))
        return Trajectory(plan_id=1, pieces=[g, a])

    ok = True
    for name, broken, want in (("连续轨迹", False, True), ("故意断开", True, False)):
        print(f"\n########## 自测：{name}（期望{'通过' if want else '不通过'}）##########")
        traj = make(broken)
        print(traj.summary())
        c = Check()
        check_time(traj, c, tol_time)
        check_continuity(traj, c, tol_pos, tol_vel)
        check_accel_continuity(traj, c)
        check_coeffs(traj, c)
        check_frame(c)
        got = c.report()
        if got != want:
            print(f"  ⚠️ 检查器行为异常：期望 {want} 实际 {got}")
            ok = False
    print(f"\n自测结论：{'✅ 检查器行为正确' if ok else '❌ 检查器有问题'}")
    return ok


def main():
    ap = argparse.ArgumentParser(description="SRP 轨迹离线验收（调试入口）")
    ap.add_argument("yaml", nargs="?", help="ros2 topic echo 存下的轨迹 YAML")
    ap.add_argument("--csv", default="", help="把 NED 采样写成 CSV")
    ap.add_argument("--dt", type=float, default=0.02)
    ap.add_argument("--json", default="", help="把判据结果写成 JSON")
    ap.add_argument("--selftest", action="store_true", help="自测检查器")
    args = ap.parse_args()

    if args.selftest:
        return 0 if selftest() else 1
    if not args.yaml:
        ap.error("需要轨迹 YAML，或用 --selftest")

    traj = Trajectory.from_yaml(args.yaml)
    print(traj.summary())
    res = run_checks(traj)
    print_report(res)

    ends = res["boundaries"]
    print("\n" + "-" * 78)
    print("边界条件")
    print("-" * 78)
    for label, cn in (("start", "起点"), ("end", "终点")):
        e = ends[label]
        print(f"  {cn}  ENU ({e['enu'][0]:+7.3f},{e['enu'][1]:+7.3f},{e['enu'][2]:+7.3f})  "
              f"速度 {e['speed_mps']:.3f} m/s")
    for sw in ends["mode_switches"]:
        print(f"  切换  {sw['from']}→{sw['to']}  t={sw['at_s']:.2f}s  "
              f"速度 {sw['speed_mps']:.3f} m/s  高度 {sw['height_m']:.3f} m")

    if args.csv:
        write_csv(traj, args.csv, args.dt)
    if args.json:
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump(res, f, ensure_ascii=False, indent=2)
        print(f"判据结果已写出 {args.json}")
    return 0 if res["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
