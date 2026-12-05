#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""check_walls.py —— 检查轨迹是否穿过迷宫的 A/B/C 三面墙 / 边界墙

依据 px4_changes/gz/airground_obstacles.sdf 的真实尺寸：

  maze_wall_a : pose (7.5, -3.0, 0.4)  size 0.2 x 6.0 x 0.8   世界 y∈[-6,0]
  maze_wall_b : pose (9.3,  3.0, 0.4)  size 0.2 x 6.0 x 0.8   世界 y∈[0, 6]
  maze_wall_c : pose (11.0,-3.0, 0.4)  size 0.2 x 6.0 x 0.8   世界 y∈[-6,0]
  boundary_west/east : x = -6 / 12, size 0.2 x 12.2 x 3.4
  boundary_north/south : y = 6 / -6, size 18.2 x 0.2 x 3.4

轨迹坐标是「相对入口 (6.0, -1.7)」，本脚本把它加回去变成世界坐标再判。
"""
import sys

import numpy as np

from trajectory import Trajectory

ORG = np.array([6.0, -1.7])       # robot_pose.txt 的 x,y

# (名字, x 范围, y 范围)  —— 世界坐标
# ⚠️ 2026-12-06：世界几何变了（加长直道），这里必须同步，否则会误报
#    「boundary_east 穿墙」—— 东边界已从 x=12 挪到 x=20。
WALLS = [
    ("maze_wall_a", (7.4, 7.6), (-6.0, 0.0)),
    ("maze_wall_b", (9.2, 9.4), (0.0, 6.0)),
    ("maze_wall_c", (10.9, 11.1), (-6.0, 0.0)),
    ("lane_south", (11.6, 18.6), (1.0, 1.2)),
    ("lane_north", (11.6, 18.6), (3.8, 4.0)),
    ("lane_end", (18.6, 18.8), (1.1, 3.9)),
    ("boundary_west", (-6.1, -5.9), (-6.1, 6.1)),
    ("boundary_east", (19.9, 20.1), (-6.1, 6.1)),
    ("boundary_north", (-6.1, 20.1), (5.9, 6.1)),
    ("boundary_south", (-6.1, 20.1), (-6.1, -5.9)),
]

CLEAR = 0.0     # 要求的最小余隙（m），>0 表示必须离墙表面这么远


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "capture/plan_sites.yaml"
    traj = Trajectory.from_yaml(path)
    T = traj.total_duration
    ts = np.arange(0.0, T + 1e-9, 0.01)
    P = np.array([traj.position(t)[:2] for t in ts]) + ORG

    print("=" * 70)
    print(f"【穿墙检查】{path}   {len(traj.pieces)} 段 / {T:.2f} s")
    print(f"  世界坐标 x[{P[:,0].min():+.2f},{P[:,0].max():+.2f}] "
          f"y[{P[:,1].min():+.2f},{P[:,1].max():+.2f}]")
    print("=" * 70)

    bad = 0
    for name, (x0, x1), (y0, y1) in WALLS:
        # 轨迹点到该矩形的最小距离（矩形外为正，内侧为负）
        dx = np.maximum(np.maximum(x0 - P[:, 0], P[:, 0] - x1), 0.0)
        dy = np.maximum(np.maximum(y0 - P[:, 1], P[:, 1] - y1), 0.0)
        inside = (P[:, 0] > x0) & (P[:, 0] < x1) & (P[:, 1] > y0) & (P[:, 1] < y1)
        dmin = float(np.min(np.hypot(dx, dy)))
        hit = int(inside.sum())
        if hit:
            bad += 1
            k = int(np.argmax(inside))
            print(f"  ❌ {name:16s} 穿墙 {hit} 个采样点  "
                  f"首处 世界({P[k,0]:+.2f},{P[k,1]:+.2f})")
        else:
            tag = "✅" if dmin >= CLEAR else "⚠️"
            print(f"  {tag} {name:16s} 最小距离 {dmin:.3f} m")

    print("-" * 70)
    if bad:
        print(f"  ❌ {bad} 面墙被穿过")
        return 1
    print("  ✅ 未穿过任何墙")
    return 0


if __name__ == "__main__":
    sys.exit(main())
