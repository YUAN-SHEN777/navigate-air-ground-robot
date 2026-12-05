#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""check_ground_walls.py —— 用**实际跑出来的地面段轨迹**检查是否穿墙

`track_ground.csv` 的 n/e 是 PX4 EKF 的 NED 绝对坐标。
ENU 世界坐标：x = east = e，y = north = n（z 忽略，地面段 fixed_z=0.095）。

墙几何取自 px4_changes/gz/airground_obstacles.sdf（世界 ENU）：
  maze_wall_a : pose (7.5, -3.0)  size 0.2 x 6.0   世界 y∈[-6, 0]
  maze_wall_b : pose (9.3,  3.0)  size 0.2 x 6.0   世界 y∈[0, 6]
  maze_wall_c : pose (11.0,-3.0)  size 0.2 x 6.0   世界 y∈[-6, 0]
  边界墙      : x = -6 / 12，y = ±6
"""
import sys

import numpy as np

PATH = sys.argv[1] if len(sys.argv) > 1 else "results/latest/track_ground.csv"

d = np.genfromtxt(PATH, delimiter=",", names=True)
# ENU：x=east，y=north
P = np.column_stack([d["e"], d["n"]])

WALLS = [
    ("maze_wall_a", (7.4, 7.6), (-6.0, 0.0)),
    ("maze_wall_b", (9.2, 9.4), (0.0, 6.0)),
    ("maze_wall_c", (10.9, 11.1), (-6.0, 0.0)),
    ("boundary_west", (-6.1, -5.9), (-6.1, 6.1)),
    ("boundary_east", (11.9, 12.1), (-6.1, 6.1)),
    ("boundary_north", (-6.1, 12.1), (5.9, 6.1)),
    ("boundary_south", (-6.1, 12.1), (-6.1, -5.9)),
]

print("=" * 72)
print(f"【实际地面轨迹穿墙检查】{PATH}")
print(f"  {len(P)} 帧 / {d['t'][-1]:.1f} s")
print(f"  世界 ENU  x[{P[:,0].min():+.2f},{P[:,0].max():+.2f}] "
      f"y[{P[:,1].min():+.2f},{P[:,1].max():+.2f}]")
print(f"  起点 ({P[0,0]:+.2f},{P[0,1]:+.2f})  →  终点 "
      f"({P[-1,0]:+.2f},{P[-1,1]:+.2f})")
print("=" * 72)

bad = 0
for name, (x0, x1), (y0, y1) in WALLS:
    dx = np.maximum(np.maximum(x0 - P[:, 0], P[:, 0] - x1), 0.0)
    dy = np.maximum(np.maximum(y0 - P[:, 1], P[:, 1] - y1), 0.0)
    inside = (P[:, 0] > x0) & (P[:, 0] < x1) & (P[:, 1] > y0) & (P[:, 1] < y1)
    dmin = float(np.min(np.hypot(dx, dy)))
    hit = int(inside.sum())
    if hit:
        bad += 1
        k = int(np.argmax(inside))
        print(f"  ❌ {name:16s} 穿墙 {hit} 帧  首处 "
              f"({P[k,0]:+.2f},{P[k,1]:+.2f})  t={d['t'][k]:.1f}s")
    else:
        print(f"  ✅ {name:16s} 最小距离 {dmin:.3f} m")

print("-" * 72)
print(f"  {'❌ %d 面墙被穿过' % bad if bad else '✅ 实际轨迹未穿过任何墙'}")
sys.exit(1 if bad else 0)
