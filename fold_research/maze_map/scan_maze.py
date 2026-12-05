#!/usr/bin/env python3
"""scan_maze.py —— 在 Gazebo 里把机器人传送到多个观测点，累积雷达点云成完整地图

为什么需要多点
--------------
2026-12-05 实测：站在迷宫入口 (5.5, −1.7) 扫 12 s，只能看到 A 墙（92 点），
B 墙 14 点、C 墙 1 点 ——**后面的墙被前面的挡住了**。这是真实雷达的固有特性，
也正是「为什么要用真实雷达而不是上帝视角烘焙点云」的意义。

对离线规划，解决办法是把机器人依次放到几个能看见不同区域的点，累积成一张图。

用法（主机，ROS Humble + 正在跑的 Gazebo）：
    source /opt/ros/humble/setup.bash
    GZ_PARTITION=fold python3 scan_maze.py
"""

import os
import subprocess
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

WORLD = os.environ.get("GZ_WORLD", "airground_obstacles")
MODEL = "airground_0"
SENSOR_Z = 0.06            # base_link → 雷达的 z 偏置（model.sdf 里 <pose>0 0 0.06）
N_FRAMES = 8
VOXEL = 0.05
# ★ teleport 后必须等这么久再收帧。gz 的 gpu_lidar 5 Hz + BEST_EFFORT
#   桥接，队列里还压着上一个站点的帧；不排空就会串帧。
SETTLE_S = 3.0

# (x, y, yaw_deg) —— ENU。选点是按「能看见哪面墙」来的：
#   ① 入口      看 A 墙西面 + flight_barrier 东面
#   ② A 北通道  越过 A 墙缺口，看 B 墙西面
#   ③ A 南通道  看 B 墙缺口与 B 墙东侧
#   ④ B 东通道  看 C 墙西面与缺口
STATIONS = [
    (0.5, 0.0, 0.0),      # 起点区（规划起点 (0,0) 必须"已观测"，否则列检查判未知=障碍）
    (4.2, -2.5, 0.0),     # flight_barrier 东侧南
    (4.2, 2.5, 0.0),      # flight_barrier 东侧北
    (5.5, -1.7, 0.0),
    (8.4, 2.5, 0.0),
    (8.4, -2.5, 0.0),
    (10.2, 0.0, 0.0),
    # ★ 2026-12-06 新增：长直道（x∈[11.6,18.6], y∈[1.2,3.8]）
    #   迷宫通道只有 1.8 m 宽、每 1.8~2.5 m 一个 90° 弯 ⇒ 弯道 v ≤0.33 m/s，
    #   平均只能 0.49 m/s。7 m 纯直线才能验证 ground_speed=1.3。
    #   站点 y=2.5 与直道中心线一致，距两侧墙各 1.3 m（> SELF_R 0.45）。
    (13.0, 2.5, 0.0),
    (16.5, 2.5, 0.0),
]


def teleport(x, y, z=0.12, yaw_deg=0.0):
    """调用 Gazebo set_pose 服务。yaw 用四元数（只有 z 分量）。"""
    h = np.radians(yaw_deg) / 2.0
    req = (f'name: "{MODEL}" position: {{x: {x}, y: {y}, z: {z}}} '
           f'orientation: {{x: 0.0, y: 0.0, z: {np.sin(h):.6f}, w: {np.cos(h):.6f}}}')
    env = dict(os.environ, GZ_PARTITION=os.environ.get("GZ_PARTITION", "fold"))
    r = subprocess.run(
        ["gz", "service", "-s", f"/world/{WORLD}/set_pose",
         "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
         "--timeout", "3000", "--req", req],
        capture_output=True, text=True, env=env, timeout=10)
    return "data: true" in r.stdout


def true_pose():
    """读回 MODEL 的真实世界位姿 (x, y, z)。

    ⚠️ 不能用 STATIONS 的名义值：teleport 传 z=0.12 但机器人会落到
    z≈0.083（地面接触），x/y 也可能被推挤。用名义值会让整图偏移。
    """
    r = subprocess.run(
        ["gz", "topic", "-e", "-t", f"/world/{WORLD}/pose/info", "-n", "1"],
        capture_output=True, text=True,
        env=dict(os.environ, GZ_PARTITION=os.environ.get("GZ_PARTITION", "fold")),
        timeout=15)
    lines = r.stdout.splitlines()
    for i, ln in enumerate(lines):
        if ln.strip() != f'name: "{MODEL}"':
            continue
        x = y = z = None
        for k in range(i, min(i + 12, len(lines))):
            t = lines[k].strip()
            if t.startswith("x:") and x is None:
                x = float(t.split(":")[1])
            elif t.startswith("y:") and y is None:
                y = float(t.split(":")[1])
            elif t.startswith("z:") and z is None:
                z = float(t.split(":")[1])
            if None not in (x, y, z):
                break
        if None not in (x, y, z):
            return x, y, z
    return None


class Collector(Node):
    def __init__(self):
        super().__init__("maze_scanner")
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=5)
        self.frames = []
        self.create_subscription(PointCloud2, "/livox/lidar_points", self.cb, qos)

    def cb(self, m):
        if len(self.frames) >= N_FRAMES:
            return
        p = np.array([[q[0], q[1], q[2]]
                      for q in pc2.read_points(m, field_names=("x", "y", "z"))],
                     dtype=float)
        if len(p):
            p = p[np.isfinite(p).all(axis=1)]
            if len(p):
                self.frames.append(p)


def main():
    rclpy.init()
    node = Collector()
    all_pts = []
    station_clouds = []      # 每个站点「合并 8 帧后」的点云（世界坐标）
    station_poses = []       # 对应站点位姿 (x, y, z)
    for i, (x, y, yaw) in enumerate(STATIONS, 1):
        ok = teleport(x, y, yaw_deg=yaw)
        # ★ 关键：settle 期间必须持续 spin，把 DDS 队列里【上一个站位】的
        #   点云消息全部消费掉，然后再 clear。只 sleep 不 spin 的话，clear()
        #   只清了内存中的帧，排队的旧消息会在 clear 之后才被 spin 消费，
        #   于是本站点云里混入上一站点的局部坐标 → 按本站点位姿变换后错位。
        #   实测症状：世界 (5.60,-1.70,z1.2~1.9) 出现 SDF 里不存在的竖直面。
        _t_settle = time.time()
        while time.time() - _t_settle < SETTLE_S:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.frames.clear()
        rclpy.spin_once(node, timeout_sec=0.1)   # 再吞掉一次在途消息
        node.frames.clear()
        tp = true_pose() or (x, y, 0.12)
        t0 = time.time()
        while time.time() - t0 < 12.0 and len(node.frames) < N_FRAMES:
            rclpy.spin_once(node, timeout_sec=0.2)
        n = sum(len(f) for f in node.frames)
        print(f"  站点{i} 名义({x:+.2f},{y:+.2f}) 真实"
              f"({tp[0]:+.2f},{tp[1]:+.2f},{tp[2]:.3f}) "
              f"传送{'✓' if ok else '✗'}，{len(node.frames)} 帧 / {n} 点")
        # 该站点的点云合并（8 帧平均噪声），保留**相对该站点**的形状
        if node.frames:
            station_clouds.append(np.vstack(node.frames))
            station_poses.append([tp[0], tp[1], tp[2]])
        for f in node.frames:
            g = f.copy()
            # 点云 header.frame_id = base_link，**已包含** sensor 的
            # 【实测修正】点云原点在 sensor 处（base_link + SENSOR_Z），不是 base_link。
            # 证据：直道中部天花板底面世界 z=0.45、base_link z=0.021
            #   → 密集峰出现在 local z=0.369 = 0.45-0.021-0.06  ✔ 相对 sensor
            # （若相对 base_link 应为 0.429）。故必须 + SENSOR_Z。
            g[:, 0] += tp[0]
            g[:, 1] += tp[1]
            g[:, 2] += tp[2] + SENSOR_Z
            all_pts.append(g)
    node.destroy_node()
    rclpy.shutdown()

    if not all_pts:
        print("✘ 没收到点云：检查 bridge 是否在跑（/livox/lidar_points）")
        return 1
    P = np.vstack(all_pts)
    vox = np.floor(P / VOXEL).astype(np.int64)
    _, idx = np.unique(vox, axis=0, return_index=True)
    Q = P[np.sort(idx)]
    print(f"\n合并 {len(P)} 点 → 体素({VOXEL*100:.0f}cm)降采样 {len(Q)} 点")
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "map_points_enu.csv")
    np.savetxt(out, Q, delimiter=",", header="x,y,z", comments="", fmt="%.4f")
    print(f"→ {out}")

    # ★ 分站点保存 —— **不要只存合并地图**。
    #   `map_server.cpp:cloud()` 把 TF 的平移量当作**射线起点**：
    #       update(world_points, t=sensor_position, R)
    #   如果拿整张合并地图从单一位置投射，射线会穿过近处的墙、把墙后的
    #   空间误标成 free，遮挡关系彻底错掉（实测表现为 planner 报
    #   “no safe takeoff/landing column”）。所以必须保留每个站点的
    #   原始扫描，回放时逐站点投射。
    npz = os.path.join(os.path.dirname(os.path.abspath(__file__)), "stations.npz")
    np.savez_compressed(
        npz,
        clouds=np.array([c.astype(np.float32) for c in station_clouds], dtype=object),
        poses=np.array(station_poses, dtype=np.float32),
        allow_pickle=True)
    print(f"→ {npz}（{len(station_clouds)} 个站点，供 player.py 逐站点回放）")
    for k, (x0, y0) in enumerate([(s[0], s[1]) for s in STATIONS]):
        print(f"   站点{k+1} ENU=({x0:+.2f},{y0:+.2f})  {len(station_clouds[k])} 点")
    for name, x0 in (("A墙", 7.5), ("B墙", 9.3), ("C墙", 11.0)):
        near = Q[np.abs(Q[:, 0] - x0) < 0.15]
        span = (f"y {near[:,1].min():+.1f}~{near[:,1].max():+.1f}"
                if len(near) else "（未看到）")
        print(f"  {name} x={x0}: {len(near):4d} 点  {span}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
