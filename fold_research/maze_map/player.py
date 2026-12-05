#!/usr/bin/env python3
"""player.py —— 分站点投射模式：把 4 个站点的原始扫描逐帧喂给 SRP（容器内，ROS Jazzy）

为什么必须「分站点」而不是「合并成一张图」
------------------------------------------
`map_server.cpp:cloud()` 把 TF 的平移量当成**射线原点**：

    update(points_odom, Vec3(t.x,t.y,t.z), R)

ROG-Map 对每个点做 raycast：射线经过的体素标 miss(free)，终点标 hit(occupied)。

如果拿「4 个站点合并成的一张世界图」从**单一原点**投射：
  · C 墙 (x=11.0) 的射线会从原点直穿 B 墙 (x=9.3)
  · B 墙的体素被标成 **free（miss）**
  ⇒ 后面的墙把前面的墙「擦掉」，规划器直接穿过 B 墙。

2026-12-06 实测：合并模式出的 17 段轨迹在段 12 从世界
(9.01,2.47)→(9.48,2.52) 穿过 maze_wall_b（x∈[9.2,9.4], y∈[0,6]）。
点数统计确认 B 墙 346 点都在地图里 —— 不是没扫到，是被自己的射线擦掉了。

正确做法
--------
每个站点一个独立坐标系 site_k，用**静态 TF** 给出它在 odom 下的位姿：

    odom <- site_0 : (0.0, 0.0, -0.037)     # = poses[0] - org
    odom <- site_1 : (+2.9, +4.2, -0.037)
    ...

点云消息 frame_id = site_k、数据 = **相对该站点的原始扫描**（stations.npz 的
clouds[k]，本来就是 base_link 坐标）。于是：

  · doTransform 后点自动变成 odom 坐标（世界 − org）        -> 地图位置对
  · t = 站点位置，即该帧真正的射线原点                       -> 遮挡关系对

静态 TF 在整个时间轴上有效，不存在「TF 还没进 buffer」的时序问题。

坐标约定
--------
  · org = robot_pose.txt = 迷宫入口 (6.00, −1.70, 0.12)
  · odom 原点 = org；/odom 报 (0, 0, 0.12)（z 必须 > ground_z−0.01 = 0.085，
    否则 bodyFree(start) 直接失败，planner 抛 "no safe takeoff/landing column"）
  · 规划出的轨迹坐标天然是「相对入口」，与 ground_follow.run_follow() 的
    首帧对齐逻辑一致

用法（容器内）：
    source /opt/ros/jazzy/setup.bash
    python3 /work/maze_map/player.py
"""

import math
import os

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

NPZ = os.environ.get("MAZE_NPZ", "/work/maze_map/stations.npz")
POSE_FILE = os.environ.get("MAZE_POSE", "/work/maze_map/robot_pose.txt")
MODE = os.environ.get("MAZE_MODE", "Ground")
# ★ 2026-12-06：`/odom` 报的机体高度（odom 系，地面≈0.12）。
#   默认 0.12 = 车在地面的机身高度；设成 1.5 就是"飞机悬停在 1.5 m"，
#   用于让 SRP 规划 **air→land→ground 一次到底**的混合轨迹
#   （起点在空中，终点在直道末端的地面）。
#   ⚠️ 只改 `/odom` 的 z，**不改点云平移** —— 点云 z 是相对 odom 原点
#      （世界地面），二者定义不同，混用会让整张地图上下错位。
ODOM_Z = float(os.environ.get("MAZE_ODOM_Z", "0.12"))

SELF_R = 0.45        # 剔除以站点为原点的机身回波（车体半径 ≈0.28 + 余量）
VOXEL = 0.12         # 与 rog_map.yaml 的 resolution 一致
SITE_HZ = 4.0        # 每站点轮换频率（4 站点 → 整图每秒扫一遍）


def read_pose():
    """读入口位姿 (x, y, z, yaw)。"""
    try:
        with open(POSE_FILE, "r", encoding="utf-8") as f:
            p = f.read().split()
        if len(p) < 3:
            return None
        x, y, z = float(p[0]), float(p[1]), float(p[2])
        yaw = math.radians(float(p[3])) if len(p) > 3 else 0.0
        return x, y, z, yaw
    except Exception:                                            # noqa: BLE001
        return None


class Player(Node):
    def __init__(self):
        super().__init__("maze_map_player")
        org = read_pose() or (6.0, -1.7, 0.12, 0.0)
        self.org = org

        d = np.load(NPZ, allow_pickle=True)
        clouds, poses = d["clouds"], d["poses"]
        if len(clouds) != len(poses):
            raise RuntimeError("stations.npz 里 clouds 与 poses 数量不一致")

        # ---------- 静态 TF：odom <- site_k ----------
        static = StaticTransformBroadcaster(self)
        tfs = []
        stamp = self.get_clock().now().to_msg()
        self.site_pts = []
        for k, pos in enumerate(poses):
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = "odom"
            tf.child_frame_id = f"site_{k}"
            tf.transform.translation.x = float(pos[0]) - org[0]
            tf.transform.translation.y = float(pos[1]) - org[1]
            tf.transform.translation.z = float(pos[2]) - org[2]
            tf.transform.rotation.w = 1.0
            tfs.append(tf)

            q = np.asarray(clouds[k], dtype=np.float32)
            # (1) 去穿地点：地面在 base_link 系约为 z=-0.083，低于 -0.06 的是噪声
            q = q[q[:, 2] > -0.06]
            # (2) 去机身回波：站点自身 0.45 m 内
            q = q[np.hypot(q[:, 0], q[:, 1]) > SELF_R]
            # (3) 体素降采样（对齐地图分辨率）
            vox = np.floor(q / VOXEL).astype(np.int64)
            _, idx = np.unique(vox, axis=0, return_index=True)
            self.site_pts.append(q[np.sort(idx)])
        static.sendTransform(tfs)
        self.get_logger().info(
            "站点数 %d，静态 TF(odom<-site_k) 已发布；各站点点数 %s"
            % (len(self.site_pts), [len(p) for p in self.site_pts]))

        best = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                          history=HistoryPolicy.KEEP_LAST)
        latch = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           history=HistoryPolicy.KEEP_LAST)
        self.pub_cloud = self.create_publisher(PointCloud2, "/livox/lidar_points", best)
        self.pub_odom = self.create_publisher(Odometry, "/odom", 10)
        self.pub_mode = self.create_publisher(String, "/air_ground_robot/mode_state", latch)
        self.tf_br = TransformBroadcaster(self)

        self.k = 0
        self.create_timer(1.0 / SITE_HZ, self.tick_cloud)
        self.create_timer(0.05, self.tick_odom)
        self.create_timer(1.0, self.tick_mode)

    # ---------------- 点云：每 tick 轮换一个站点 ----------------
    def tick_cloud(self):
        k = self.k % len(self.site_pts)
        self.k += 1
        pts = self.site_pts[k]
        m = PointCloud2()
        m.header.stamp = self.get_clock().now().to_msg()
        # frame_id 必须是站点的静态坐标系，不能是 odom：
        #   map_server 用 lookupTransform(odom, frame_id) 的 translation
        #   当射线原点；frame_id=odom 会退化成恒等变换，t 恒为 0。
        m.header.frame_id = f"site_{k}"
        m.height = 1
        m.width = len(pts)
        m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32,
                               count=1) for i, n in enumerate(("x", "y", "z"))]
        m.is_bigendian = False
        m.point_step = 12
        m.row_step = 12 * len(pts)
        m.is_dense = True
        m.data = pts.tobytes()
        self.pub_cloud.publish(m)

    # ---------------- /odom：规划起点 ----------------
    def tick_odom(self):
        stamp = self.get_clock().now().to_msg()
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = "odom"
        tf.child_frame_id = "base_link"
        # z 必须是「离地高度」，不能是 0：
        #    bodyFree() 第一行 p.z() < s.ground_z - 0.01 -> false，
        #    ground_z=0.095 ⇒ 起点 z 必须 > 0.085。
        z0 = ODOM_Z
        tf.transform.translation.z = z0
        tf.transform.rotation.w = 1.0
        self.tf_br.sendTransform(tf)

        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = "odom"
        o.child_frame_id = "base_link"
        o.pose.pose.position.z = z0
        o.pose.pose.orientation.w = 1.0
        self.pub_odom.publish(o)

    def tick_mode(self):
        self.pub_mode.publish(String(data=MODE))


def main():
    rclpy.init()
    n = Player()
    for _ in range(3):
        n.tick_cloud()
        n.tick_odom()
        n.tick_mode()
        rclpy.spin_once(n, timeout_sec=0.05)
    n.get_logger().info(
        f"分站点投射模式：点云 frame=site_k（local 坐标），"
        f"静态 TF 给出站点在 odom 下的位置；/odom z={ODOM_Z:.2f}")
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
