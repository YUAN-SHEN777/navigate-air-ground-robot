#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""008-p4-mission —— 在自建的「必须转弯」世界里跑完整任务链

    python3 run.py world [--install]   生成世界 SDF（--install 装到 PX4 worlds）
    python3 run.py plan                航点 → 5 次多项式轨迹 + 离线验收
    python3 run.py check               只跑判据
    python3 run.py fly                 起 PX4 SITL 实飞

## 为什么要自建世界

007 用的 SRP 测试世界里，墙贯穿全域 y（只能垂直翻越）、悬空梁只有 ±0.25 m 宽，
几何上几乎不产生水平转弯 —— 实测航迹角全程只在 38.5°~64.5° 之间摆动。
本实验用**三道错位墙**强制蛇形绕行：墙高 2.2 m 而飞行高度 1.2 m，无法飞越，
只能从 y 向空档左右摆，累计航向变化目标 ≥90°。

## 为什么不接 SRP

先把「世界 + 任务链」单独验证清楚。轨迹由航点直接生成（5 次多项式），
不依赖 MINCO。之后可以把同一份 SDF 交给 SRP 做规划对照。

退出码：0 通过 / 1 判据未达成 / 2 环境错误
"""
from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(HERE, "config.json")
RESULTS_DIR = os.path.join(HERE, "results")

EXIT_OK, EXIT_CRITERIA, EXIT_ENV = 0, 1, 2


class EnvError(RuntimeError):
    pass


def say(msg: str) -> None:
    print(f"[008] {msg}", flush=True)


def warn(msg: str) -> None:
    print(f"[008] ⚠️ {msg}", flush=True)


def load_config() -> dict:
    with open(CONFIG_PATH, "r", encoding="utf-8") as f:
        return json.load(f)


# ============================================================ SDF 生成
_HEADER = """<?xml version="1.0" encoding="UTF-8"?>
<sdf version="1.9">
  <world name="{name}">
    <physics type="{ptype}">
      <max_step_size>{step}</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>{rate}</real_time_update_rate>
    </physics>
    <gravity>{gx} {gy} {gz}</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <scene>
      <grid>false</grid>
      <ambient>0.4 0.4 0.4 1</ambient>
      <background>0.7 0.7 0.7 1</background>
      <shadows>true</shadows>
    </scene>
"""

# ⚠️ SRP 用 ros_gz_sim 启动，必须由 world 显式声明系统插件，否则
#    `/world/<name>/create` 服务不存在，create 节点会无限等待。
#    PX4 侧则相反：gz_bridge 会自己初始化系统，重复声明会冲突。
_SYSTEMS = """    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
"""

_GROUND = """    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>1 1</size>
            </plane>
          </geometry>
          <surface>
            <friction>
              <ode>
                <mu>{mu}</mu>
                <mu2>{mu2}</mu2>
              </ode>
            </friction>
            <bounce/>
            <contact/>
          </surface>
        </collision>
        <visual name="visual">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>{size} {size}</size>
            </plane>
          </geometry>
          <material>
            <ambient>0.8 0.8 0.8 1</ambient>
            <diffuse>0.8 0.8 0.8 1</diffuse>
            <specular>0.8 0.8 0.8 1</specular>
          </material>
        </visual>
        <pose>0 0 0 0 -0 0</pose>
        <inertial>
          <pose>0 0 0 0 -0 0</pose>
          <mass>1</mass>
          <inertia>
            <ixx>1</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>1</iyy><iyz>0</iyz><izz>1</izz>
          </inertia>
        </inertial>
        <enable_wind>false</enable_wind>
      </link>
      <pose>0 0 0 0 -0 0</pose>
      <self_collide>false</self_collide>
    </model>
"""

_BOX = """    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {z} {roll} {pitch} {yaw}</pose>
      <link name="link">
        <collision name="collision">
          <geometry>
            <box><size>{sx} {sy} {sz}</size></box>
          </geometry>
          <surface>
            <friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction>
          </surface>
        </collision>
        <visual name="visual">
          <geometry>
            <box><size>{sx} {sy} {sz}</size></box>
          </geometry>
          <material>
            <ambient>{ar} {ag} {ab} 1</ambient>
            <diffuse>{dr} {dg} {db} 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""

_CYL = """    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {z} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry>
            <cylinder><radius>{r}</radius><length>{h}</length></cylinder>
          </geometry>
          <surface>
            <friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction>
          </surface>
        </collision>
        <visual name="visual">
          <geometry>
            <cylinder><radius>{r}</radius><length>{h}</length></cylinder>
          </geometry>
          <material>
            <ambient>{ar} {ag} {ab} 1</ambient>
            <diffuse>{dr} {dg} {db} 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""

# 降落区只做视觉标记：做成极薄的盒子且**不带 collision**，
# 避免 2 mm 薄板与地面之间产生穿模抖动。
_PAD = """    <model name="landing_pad">
      <static>true</static>
      <pose>{cx} {cy} 0.002 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry>
            <box><size>{sx} {sy} 0.004</size></box>
          </geometry>
          <material>
            <ambient>0.15 0.55 0.25 1</ambient>
            <diffuse>0.20 0.70 0.30 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""

_TAIL = """    <light name="sunUTC" type="directional">
      <pose>0 0 500 0 -0 0</pose>
      <cast_shadows>true</cast_shadows>
      <intensity>1</intensity>
      <direction>0.001 0.625 -0.78</direction>
      <diffuse>0.904 0.904 0.904 1</diffuse>
      <specular>0.271 0.271 0.271 1</specular>
      <attenuation>
        <range>2000</range>
        <linear>0</linear>
        <constant>1</constant>
        <quadratic>0</quadratic>
      </attenuation>
      <spot>
        <inner_angle>0</inner_angle>
        <outer_angle>0</outer_angle>
        <falloff>0</falloff>
      </spot>
    </light>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>47.397971057728974</latitude_deg>
      <longitude_deg>8.546163739800146</longitude_deg>
      <elevation>0</elevation>
    </spherical_coordinates>
  </world>
</sdf>
"""


def build_world_sdf(cfg: dict, world_name: str | None = None,
                   systems: bool = False) -> str:
    """按 config 的 world 段生成 SDF 全文。

    world_name: 覆盖世界名。SRP 的 simulation.launch.py 要求世界名必须是
                `default`，而 PX4 用 PX4_GZ_WORLD 按名字找文件，两者需要不同值。
    """
    w = cfg["world"]
    name = world_name or w["name"]
    phys = w.get("physics", {})
    g = w.get("gravity", [0.0, 0.0, -9.8])
    parts = [_HEADER.format(name=name,
                            ptype="ignored" if systems else "ode",
                            step=phys.get("max_step_size", 0.001),
                            rate=phys.get("real_time_update_rate", 1000),
                            gx=g[0], gy=g[1], gz=g[2])]
    if systems:
        parts.append(_SYSTEMS)
    mu = float(w.get("ground_friction", 1.0))
    parts.append(_GROUND.format(mu=mu, mu2=mu,
                                size=float(w.get("ground_size_m", 40.0))))

    for ob in w.get("obstacles", []):
        shape = ob.get("shape", "box")
        pose = list(ob["pose"]) + [0.0, 0.0, 0.0]
        if shape == "box":
            s = ob["size"]
            parts.append(_BOX.format(name=ob["name"],
                                     x=pose[0], y=pose[1], z=pose[2],
                                     roll=0.0, pitch=0.0, yaw=0.0,
                                     sx=s[0], sy=s[1], sz=s[2],
                                     ar=0.55, ag=0.35, ab=0.25,
                                     dr=0.65, dg=0.45, db=0.35))
        elif shape == "cylinder":
            parts.append(_CYL.format(name=ob["name"],
                                     x=pose[0], y=pose[1], z=pose[2],
                                     r=float(ob["radius"]), h=float(ob["length"]),
                                     ar=0.45, ag=0.45, ab=0.55,
                                     dr=0.55, dg=0.55, db=0.70))
        else:
            raise EnvError(f"未知障碍形状 {shape!r}（name={ob.get('name')}）")

    # ---- 走廊侧墙：把可通行区限制在 y∈[-half_w, +half_w] ----
    cor = w.get("corridor")
    if cor:
        hw = float(cor["y_half_width"])
        xs, xe = float(cor["x_start"]), float(cor["x_end"])
        hh = float(cor.get("wall_height", 2.0))
        th = float(cor.get("wall_thickness", 0.3))
        for side, yc in (("neg", -hw - th / 2), ("pos", hw + th / 2)):
            parts.append(_BOX.format(name=f"corridor_wall_{side}",
                                     x=0.5 * (xs + xe), y=yc, z=hh / 2,
                                     roll=0.0, pitch=0.0, yaw=0.0,
                                     sx=xe - xs, sy=th, sz=hh,
                                     ar=0.35, ag=0.35, ab=0.40,
                                     dr=0.45, dg=0.45, db=0.52))

    # ---- 斜坡 + 平台 ----
    sl = w.get("slope")
    if sl and sl.get("enabled", False):
        th_rad = math.radians(float(sl["angle_deg"]))
        L = float(sl["length"])
        W = float(sl["width"])
        tk = float(sl.get("thickness", 0.1))
        x0 = float(sl["start_x"])
        yc = float(sl.get("y_center", 0.0))
        # 让板的**下边沿**贴地：中心沿坡方向各偏 L/2、法向偏 tk/2
        cx = x0 + 0.5 * L * math.cos(th_rad) + 0.5 * tk * math.sin(th_rad)
        cz = 0.5 * L * math.sin(th_rad) + 0.5 * tk * math.cos(th_rad)
        # SDF 的 pitch 绕 y 轴右手向：正值使 +x 端下降，所以抬高 +x 端要用负值
        parts.append(_BOX.format(name="slope",
                                 x=cx, y=yc, z=cz,
                                 roll=0.0, pitch=-th_rad, yaw=0.0,
                                 sx=L, sy=W, sz=tk,
                                 ar=0.50, ag=0.50, ab=0.35,
                                 dr=0.62, dg=0.62, db=0.42))
        pl = float(sl.get("platform_length", 0.0))
        if pl > 0.0:
            z_top = L * math.sin(th_rad) + tk * math.cos(th_rad)
            px = x0 + L * math.cos(th_rad) + 0.5 * pl + tk * math.sin(th_rad)
            parts.append(_BOX.format(name="slope_platform",
                                     x=px, y=yc, z=z_top - 0.5 * tk,
                                     roll=0.0, pitch=0.0, yaw=0.0,
                                     sx=pl, sy=W, sz=tk,
                                     ar=0.50, ag=0.50, ab=0.35,
                                     dr=0.62, dg=0.62, db=0.42))

    pad = w.get("landing_pad")
    if pad:
        cx = 0.5 * (pad["x0"] + pad["x1"])
        cy = 0.5 * (pad["y0"] + pad["y1"])
        parts.append(_PAD.format(cx=cx, cy=cy,
                                 sx=pad["x1"] - pad["x0"],
                                 sy=pad["y1"] - pad["y0"]))

    parts.append(_TAIL)
    return "".join(parts)


def do_world(cfg: dict, install: bool) -> int:
    """生成世界 SDF，可选装到 PX4 的 worlds 目录。"""
    w = cfg["world"]
    name = w["name"]
    text = build_world_sdf(cfg)

    out_dir = os.path.join(HERE, "world")
    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, f"{name}.sdf")
    with open(out_path, "w", encoding="utf-8") as f:
        f.write(text)
    say(f"已写出 {out_path}（{len(text)} 字节，"
        f"{len(w.get('obstacles', []))} 个障碍）")

    # SRP 版：只改 <world name>，因为 simulation.launch.py 要求必须是 default
    srp_name = w.get("srp_world_name", "default")
    srp_path = os.path.join(out_dir, f"{name}_srp.sdf")
    with open(srp_path, "w", encoding="utf-8") as f:
        f.write(build_world_sdf(cfg, world_name=srp_name, systems=True))
    say(f"已写出 {srp_path}（world name={srp_name}，给 SRP 用）")

    # 几何自检：航点是否撞到障碍 / 是否真的能过空档
    rep = check_world_geometry(cfg)
    for it in rep["items"]:
        print(f"  {'✅' if it['ok'] else '❌'} {it['name']:30s} {it['detail']}")
    if not rep["ok"]:
        warn("世界几何自检未通过，先别装到 PX4")

    if install:
        px4 = os.path.expanduser(cfg["paths"]["px4_root"])
        dst_dir = os.path.join(px4, cfg["paths"]["px4_worlds"])
        if not os.path.isdir(dst_dir):
            raise EnvError(f"找不到 PX4 worlds 目录：{dst_dir}")
        dst = os.path.join(dst_dir, f"{name}.sdf")
        shutil.copyfile(out_path, dst)
        say(f"已安装到 {dst}")
        say(f"用 WORLD={name} bash scripts/run_sitl.sh 加载")

        # 同时装到 SRP 的 worlds 目录（宿主机路径，容器内 /work 是同一份）
        srp_worlds = os.path.expanduser(
            "~/srp_work/srp/air_ground_robot_simulation/bringup/worlds")
        if os.path.isdir(srp_worlds):
            sdst = os.path.join(srp_worlds, f"{name}.sdf")
            shutil.copyfile(srp_path, sdst)
            say(f"已安装到 SRP：{sdst}（world name={srp_name}）")

    return EXIT_OK if rep["ok"] else EXIT_CRITERIA


# ============================================================ 几何自检
def _box_bounds(ob):
    """返回 (x0, x1, y0, y1, z0, z1)"""
    sx, sy, sz = ob["size"]
    cx, cy, cz = ob["pose"]
    return (cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2,
            cz - sz / 2, cz + sz / 2)


def _seg_hits_box(p0, p1, ob, n=400):
    """线段 p0→p1 是否穿过 box（采样法，够用且不会漏）。"""
    b = _box_bounds(ob)
    for t in np.linspace(0.0, 1.0, n):
        p = p0 + (p1 - p0) * t
        if b[0] <= p[0] <= b[1] and b[2] <= p[1] <= b[3] and b[4] <= p[2] <= b[5]:
            return True
    return False


def check_world_geometry(cfg: dict) -> dict:
    """世界几何自检 —— 检查的不是"能不能飞"，而是"这个实验设计成不成立"：

    ① 每个任务的直线（地面高度）必须被自己的关卡挡住，否则任务没有挑战；
    ② 关卡1 必须全宽，地面真的绕不过去；
    ③ 关卡2 的墙必须高过 SRP 的 max_z，空中也飞不过去；
    ④ 关卡3 两侧地面通道必须宽于机身直径，地面才"能"绕 —— 否则不是决策点；
    ⑤ 三段关卡的 x 区间不重叠，任务之间互不干扰。
    """
    items = []

    def add(ok, name, detail):
        items.append({"ok": bool(ok), "name": name, "detail": detail})

    w = cfg["world"]
    obstacles = w.get("obstacles", [])
    half = float(w.get("ground_size_m", 40.0)) / 2.0
    cor = w.get("corridor") or {}
    cor_half = float(cor.get("y_half_width", half))

    # 斜坡不是 box 障碍，但为了让它参与"直线是否被挡"的检查，
    # 这里用一个**保守的 AABB** 近似它（把斜面当成实心方块）。
    obstacles_all = list(obstacles)
    sl = w.get("slope")
    if sl and sl.get("enabled", False):
        th = math.radians(float(sl["angle_deg"]))
        L, Wd = float(sl["length"]), float(sl["width"])
        obstacles_all.append({
            "name": "slope(近似AABB)", "gate": 4, "shape": "box",
            "size": [L * math.cos(th), Wd, L * math.sin(th)],
            "pose": [float(sl["start_x"]) + 0.5 * L * math.cos(th),
                     float(sl.get("y_center", 0.0)),
                     0.5 * L * math.sin(th)],
        })
    max_z = float(w.get("srp_max_z_m", 3.0))
    radius = float(w.get("srp_radius_m", 0.28))

    # ① 每个任务的地面直线必须被自己的关卡挡住
    for task in cfg["tasks"]:
        p0 = np.array(task["start"], dtype=float)
        p1 = np.array(task["goal"], dtype=float)
        hit = [ob["name"] for ob in obstacles_all
               if ob.get("gate") in task.get("gates", []) and _seg_hits_box(p0, p1, ob)]
        add(bool(hit), f"① {task['name']:<14s} 直线被挡",
            f"挡住它的：{hit}" if hit else "⚠️ 直线畅通 —— 这个任务验证不了任何决策")

    # ② 关卡1 全宽
    g1 = [o for o in obstacles if o.get("gate") == 1]
    if g1:
        cover = max(_box_bounds(o)[3] - _box_bounds(o)[2] for o in g1)
        add(cover >= 0.95 * 2 * cor_half, "② 关卡1 全宽（地面绕不过）",
            f"y 向覆盖 {cover:.1f} m / 走廊宽 {2*cor_half:.1f} m（地面平面 {2*half:.0f} m 只是底板）")
    else:
        add(False, "② 关卡1 全宽（地面绕不过）", "没有 gate=1 的障碍")

    # ③ 关卡2 高过 SRP max_z
    g2 = [o for o in obstacles if o.get("gate") == 2]
    if g2:
        hmax = min(_box_bounds(o)[5] for o in g2)
        add(hmax > max_z, "③ 关卡2 高过 SRP max_z",
            f"墙顶 {hmax:.2f} m vs SRP max_z {max_z:.2f} m")
    else:
        add(False, "③ 关卡2 高过 SRP max_z", "没有 gate=2 的障碍")

    # ④ 关卡3 两侧地面通道
    g3 = [o for o in obstacles if o.get("gate") == 3]
    if g3:
        need = 2 * radius + 0.2
        b = _box_bounds(g3[0])
        left, right = b[2] - (-cor_half), cor_half - b[3]
        add(min(left, right) >= need, "④ 关卡3 两侧可绕（决策点成立）",
            f"左 {left:.2f} m / 右 {right:.2f} m，需 ≥ {need:.2f} m")
    else:
        add(False, "④ 关卡3 两侧可绕（决策点成立）", "没有 gate=3 的障碍")

    # ⑤ 三段关卡 x 区间不重叠
    spans = {}
    for o in obstacles:
        g = o.get("gate")
        if g is None:
            continue
        b = _box_bounds(o)
        lo, hi = spans.get(g, (1e9, -1e9))
        spans[g] = (min(lo, b[0]), max(hi, b[1]))
    ok_sep, notes = True, []
    keys = sorted(spans)
    for i in range(len(keys) - 1):
        a, b = spans[keys[i]], spans[keys[i + 1]]
        gap = b[0] - a[1]
        notes.append(f"gate{keys[i]}→gate{keys[i+1]} 间隔 {gap:.2f} m")
        if gap <= 0.5:
            ok_sep = False
    add(ok_sep, "⑤ 关卡互不干扰", "；".join(notes) if notes else "只有一个关卡")

    return {"ok": all(it["ok"] for it in items), "items": items}


# ============================================================ CLI
def main(argv=None) -> int:
    cfg = load_config()
    ap = argparse.ArgumentParser(
        description="008-p4-mission 唯一入口",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="退出码：0 全部通过 / 1 判据未达成 / 2 环境错误")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p_w = sub.add_parser("world", help="生成世界 SDF")
    p_w.add_argument("--install", action="store_true",
                     help="同时装到 PX4 的 Tools/simulation/gz/worlds/")

    args = ap.parse_args(argv)
    try:
        if args.cmd == "world":
            return do_world(cfg, args.install)
    except EnvError as e:
        print(f"[008] 错误：{e}", file=sys.stderr)
        return EXIT_ENV
    return EXIT_ENV


if __name__ == "__main__":
    sys.exit(main())
