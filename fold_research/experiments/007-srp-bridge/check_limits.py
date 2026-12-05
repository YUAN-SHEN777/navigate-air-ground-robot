#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""check_limits.py —— 核验 SRP/MINCO 轨迹是否真的满足 navigation.yaml 的运动学约束

MINCO 的约束形式（optimizer.cpp:83-88）： ω = |v × a| / |v|² ≤ max_yaw_rate
这是"航向角速度"，对差速底盘等价于原地转向角速度上限。

用法：python3 check_limits.py <traj.yaml>
"""
import sys

import numpy as np

from trajectory import Trajectory

# navigation.yaml 里的约束值（容器内 /work/srp/.../config/navigation.yaml）
LIM_V = 0.60      # ground_speed
LIM_W = 0.50      # ground_max_yaw_rate
LIM_A = 0.80      # 加速度上限（IMU 侧）

yaml_path = sys.argv[1] if len(sys.argv) > 1 else "capture/plan_maze_new.yaml"
traj = Trajectory.from_yaml(yaml_path)

T = traj.total_duration
dt = 0.005
ts = np.arange(0.0, T + 1e-9, dt)

vs, ws, as_ = [], [], []
for t in ts:
    v = traj.velocity(t)
    a = traj.acceleration(t)
    sp = np.linalg.norm(v)
    vs.append(sp)
    as_.append(np.linalg.norm(a))
    if sp > 1e-4:
        # 平面情形 v×a 只有 z 分量
        cross = np.cross(v, a)
        ws.append(abs(cross[2]) / (sp * sp))
    else:
        ws.append(0.0)

vs = np.array(vs)
ws = np.array(ws)
as_ = np.array(as_)


def ok(v, lim):
    return "✅" if v <= lim else "❌ 超 %.1f%%" % (100 * (v - lim) / lim)


print("=" * 62)
print(f"【SRP 轨迹约束核验】{len(traj.pieces)} 段 / {T:.2f} s   ({yaml_path})")
print("=" * 62)
print(f"  max 速度    {vs.max():.3f} m/s     （约束 ground_speed = {LIM_V}）{ok(vs.max(), LIM_V)}")
print(f"  max 角速度  {ws.max():.3f} rad/s   （约束 ground_max_yaw_rate = {LIM_W}）{ok(ws.max(), LIM_W)}")
print(f"  max 加速度  {as_.max():.3f} m/s²   （参考上限 {LIM_A}）{ok(as_.max(), LIM_A)}")
print("-" * 62)
p0, p1 = traj.position(0.0), traj.position(T)
print(f"  起点 ({p0[0]:+.3f},{p0[1]:+.3f},{p0[2]:+.3f})  "
      f"→  终点 ({p1[0]:+.3f},{p1[1]:+.3f},{p1[2]:+.3f})  ENU")
print(f"  路径长度 {np.sum(vs) * dt:.3f} m")
print("=" * 62)
sys.exit(0 if (vs.max() <= LIM_V and ws.max() <= LIM_W) else 1)
