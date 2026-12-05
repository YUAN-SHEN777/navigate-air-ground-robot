#!/usr/bin/env python3
"""verify_stations.py —— 逐站点 teleport 后立即抓帧，验证点云坐标系是否与名义位姿自洽

对每个站点：
  1. teleport 到名义位置
  2. 等 3 s（让 gz→ROS 桥接队列里的旧帧排空）
  3. 读回 Gazebo 真实位姿（不是名义值！）
  4. 抓一帧点云，打印高空点（z>1.2，只有边界墙这么高）的 x/y 峰值
  5. 对比「真实位姿 + 峰值」是否等于墙的世界坐标

预期（若一切正确）：
  东墙 11.9, 西墙 -5.9, 北墙 5.9, 南墙 -5.9
"""
import os
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

WORLD = os.environ.get("GZ_WORLD", "airground_obstacles")
MODEL = "airground_0"
ENV = dict(os.environ, GZ_PARTITION=os.environ.get("GZ_PARTITION", "fold"))

STATIONS = [
    (5.5, -1.7, 0.0),
    (8.4, 2.5, 0.0),
    (8.4, -2.5, 0.0),
    (10.2, 0.0, 0.0),
]


def gz(*args):
    return subprocess.run(["gz", *args], capture_output=True, text=True,
                          env=ENV, timeout=15)


def teleport(x, y, z=0.12, yaw_deg=0.0):
    h = np.radians(yaw_deg) / 2.0
    req = (f'name: "{MODEL}" position: {{x: {x}, y: {y}, z: {z}}} '
           f'orientation: {{x: 0.0, y: 0.0, z: {np.sin(h):.6f}, '
           f'w: {np.cos(h):.6f}}}')
    r = gz("service", "-s", f"/world/{WORLD}/set_pose",
           "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
           "--timeout", "3000", "--req", req)
    return "data: true" in r.stdout


def true_pose():
    """读回 airground_0 的真实位姿 (x,y,z)。"""
    r = gz("topic", "-e", "-t", f"/world/{WORLD}/pose/info", "-n", "1")
    lines = r.stdout.splitlines()
    for i, ln in enumerate(lines):
        if ln.strip() == f'name: "{MODEL}"':
            x = y = z = None
            for k in range(i, min(i + 12, len(lines))):
                s = lines[k].strip()
                if s.startswith("x:") and x is None:
                    x = float(s.split(":")[1])
                elif s.startswith("y:") and y is None:
                    y = float(s.split(":")[1])
                elif s.startswith("z:") and z is None:
                    z = float(s.split(":")[1])
                if x is not None and y is not None and z is not None:
                    break
            return x, y, z
    return None


class Grab(Node):
    def __init__(self):
        super().__init__("verify_stations")
        q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                       history=HistoryPolicy.KEEP_LAST, depth=3)
        self.pts = None
        self.create_subscription(PointCloud2, "/livox/lidar_points", self.cb, q)

    def cb(self, m):
        arr = pc2.read_points(m, field_names=("x", "y", "z"), skip_nans=True)
        p = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(float)
        p = p[np.isfinite(p).all(axis=1)]
        if len(p):
            self.pts = p


def main():
    rclpy.init()
    node = Grab()
    print(f"{'站':>3} {'名义':>16} {'真实读回':>22} {'Δ':>14}")
    for i, (x, y, yaw) in enumerate(STATIONS, 1):
        ok = teleport(x, y, yaw_deg=yaw)
        # ★ 关键：等桥接队列排空，否则会拿到上一个站点的旧帧
        node.pts = None
        time.sleep(3.0)
        tp = true_pose()
        node.pts = None
        t0 = time.time()
        while node.pts is None and time.time() - t0 < 8.0:
            rclpy.spin_once(node, timeout_sec=0.2)
        if node.pts is None:
            print(f"{i:>3} 无点云")
            continue
        p = node.pts
        hi = p[(p[:, 2] > 1.2) & (p[:, 2] < 3.0)]
        info = []
        for ax, name in ((0, "x"), (1, "y")):
            if len(hi) < 10:
                info.append(f"{name}:少点")
                continue
            h, e = np.histogram(hi[:, ax], bins=30)
            k = int(np.argmax(h))
            c = (e[k] + e[k + 1]) / 2
            info.append(f"{name}峰{c:+.2f}→世界{(tp[ax] if tp else 0)+c:+.2f}")
        d = ("Δ=(%+.2f,%+.2f)" % (tp[0] - x, tp[1] - y)) if tp else "Δ=?"
        tps = ("(%+.2f,%+.2f,%+.3f)" % tp) if tp else "读回失败"
        print(f"{i:>3} ({x:+.2f},{y:+.2f}) {'✓' if ok else '✗'} "
              f"{tps:>22} {d:>14}  n={len(p):>4} | " + " | ".join(info))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
