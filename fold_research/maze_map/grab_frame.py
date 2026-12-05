#!/usr/bin/env python3
"""抓一帧 /livox/lidar_points，打印 local 坐标范围与高空点直方图。

用途：机器人在已知站点时，验证「雷达点云坐标系 == base_link」这一前提。
若 local 坐标下东墙不在 (11.9 - station_x) 处，说明坐标系假设错了。
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class Grab(Node):
    def __init__(self):
        super().__init__("grab_one")
        q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                       history=HistoryPolicy.KEEP_LAST, depth=3)
        self.pts = None
        self.create_subscription(PointCloud2, "/livox/lidar_points", self.cb, q)

    def cb(self, m):
        if self.pts is not None:
            return
        arr = point_cloud2.read_points(m, field_names=("x", "y", "z"),
                                       skip_nans=True)
        p = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(float)
        if len(p):
            self.pts = p
            self.hdr = m.header


rclpy.init()
n = Grab()
while n.pts is None:
    rclpy.spin_once(n, timeout_sec=0.5)

p = n.pts
print(f"frame_id={n.hdr.frame_id}  n={len(p)}")
print(f"  x [{p[:,0].min():+.3f}, {p[:,0].max():+.3f}]")
print(f"  y [{p[:,1].min():+.3f}, {p[:,1].max():+.3f}]")
print(f"  z [{p[:,2].min():+.3f}, {p[:,2].max():+.3f}]")

# 高空点（只有边界墙 3.4 m 高）在各轴上的分布
hi = p[(p[:, 2] > 1.2) & (p[:, 2] < 3.0)]
print(f"\n高空点 (1.2<z<3.0): {len(hi)}")
for ax, name in ((0, "x"), (1, "y")):
    h, e = np.histogram(hi[:, ax], bins=30)
    top = np.argsort(h)[::-1][:5]
    print(f"  {name} 峰值: " + ", ".join(
        f"{(e[i]+e[i+1])/2:+.2f}({h[i]})" for i in sorted(top)))
n.destroy_node()
rclpy.shutdown()
