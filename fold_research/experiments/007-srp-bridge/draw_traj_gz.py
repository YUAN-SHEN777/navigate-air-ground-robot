#!/usr/bin/env python3
"""draw_traj_gz.py —— 把 SRP 规划轨迹【画进 Gazebo 世界里】

为什么这么做
------------
Gazebo Sim 没有 RViz 那种 marker 话题，最稳的办法是用
`/world/<world>/create` 服务（`gz.msgs.EntityFactory`）把轨迹生成成一个
**静态模型**：一串小球，每点一个 link + 一个固定关节。

坐标约定
--------
`plan_*.yaml` 是 `frame_id: odom` 的 **ENU**，而 Gazebo 世界也是 ENU
（x 东 / y 北 / z 上）⇒ 轨迹点可以直接当模型内的 link pose 用，不用换算。

用法
----
    GZ_PARTITION=fold python3 draw_traj_gz.py --world airground_obstacles
    GZ_PARTITION=fold python3 draw_traj_gz.py --run results/<ts> --step 0.05
    GZ_PARTITION=fold python3 draw_traj_gz.py --clear      # 只删掉

颜色：地面段 绿 / 降落段 橙 / 起飞段 青；起点大球 = 白，终点大球 = 红。
"""

from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from trajectory import Trajectory  # noqa: E402

ENV = dict(os.environ, GZ_PARTITION=os.environ.get("GZ_PARTITION", "fold"))

# (文件名, 颜色 RGB, 说明)
SEGMENTS = [
    ("plan_ground.yaml", (0.10, 0.90, 0.20), "地面段"),
    ("plan_air.yaml",    (0.10, 0.80, 1.00), "起飞/空中段"),
    ("plan_land.yaml",   (1.00, 0.45, 0.05), "带速降落"),
]


def sample(traj: Trajectory, step: float) -> np.ndarray:
    """按弧长近似均匀采样（时间等分再按位移筛选），返回 ENU 点 (N,3)"""
    T = float(traj.total_duration)
    n = max(8, int(T / 0.02))
    ts = np.linspace(0.0, T, n + 1)
    pts = np.asarray([traj.position(float(t)) for t in ts], dtype=float)
    keep = [pts[0]]
    for p in pts[1:]:
        if np.linalg.norm(p - keep[-1]) >= step:
            keep.append(p)
    if np.linalg.norm(pts[-1] - keep[-1]) > 1e-6:
        keep.append(pts[-1])
    return np.asarray(keep, dtype=float)


def build_sdf(points_by_seg, radius: float, name: str) -> str:
    """把多段点云拼成一个静态模型"""
    links, joints = [], []
    for si, (pts, rgb) in enumerate(points_by_seg):
        col = " ".join(f"{c:.3f}" for c in rgb)
        for i, p in enumerate(pts):
            # ⚠️ link 名字带模型名前缀：否则无法从 pose/info 里分辨是哪次画的
            ln = f"{name}_s{si}_{i:04d}"
            # 每段首末点放大一点，便于辨认
            r = radius * (2.0 if i in (0, len(pts) - 1) else 1.0)
            links.append(
                f'    <link name="{ln}">\n'
                f'      <pose>{p[0]:.4f} {p[1]:.4f} {p[2]:.4f} 0 0 0</pose>\n'
                f'      <visual name="v">\n'
                f'        <geometry><sphere><radius>{r:.4f}</radius></sphere></geometry>\n'
                f'        <material>\n'
                f'          <ambient>{col} 1</ambient>\n'
                f'          <diffuse>{col} 1</diffuse>\n'
                f'          <emissive>{col} 0.4</emissive>\n'
                f'        </material>\n'
                f'      </visual>\n'
                f'    </link>'
            )
            joints.append(
                f'    <joint name="j_{ln}" type="fixed">'
                f'<parent>root</parent><child>{ln}</child></joint>'
            )
    return (
        '<?xml version="1.0"?>\n<sdf version="1.9">\n'
        f'  <model name="{name}">\n    <static>true</static>\n'
        '    <link name="root"/>\n'
        + "\n".join(links) + "\n" + "\n".join(joints) + "\n"
        "  </model>\n</sdf>\n"
    )


def gz_service(world: str, svc: str, req: str, reptype: str) -> str:
    try:
        r = subprocess.run(
            ["gz", "service", "-s", f"/world/{world}/{svc}",
             "--reqtype", "gz.msgs.EntityFactory" if svc == "create"
             else "gz.msgs.Entity",
             "--reptype", reptype, "--timeout", "5000", "--req", req],
            capture_output=True, text=True, env=ENV, timeout=20)
        return (r.stdout or "") + (r.stderr or "")
    except Exception as e:                                    # noqa: BLE001
        return f"<异常 {e}>"


def scene_text(world: str) -> str:
    """取 scene/info（比 `gz topic -e` 稳，且能列出静态模型）"""
    try:
        r = subprocess.run(
            ["gz", "service", "-s", f"/world/{world}/scene/info",
             "--reqtype", "gz.msgs.Empty", "--reptype", "gz.msgs.Scene",
             "--timeout", "5000", "--req", ""],
            capture_output=True, text=True, env=ENV, timeout=25)
        return (r.stdout or "") + (r.stderr or "")
    except Exception:                                          # noqa: BLE001
        return ""


def traj_models(world: str, prefix: str) -> list[str]:
    """场景里名字以 prefix 开头的**顶层模型**（排除 `xxx_s<seg>_<i>` 这类 link）"""
    names = set(re.findall(r'name: "([^"]+)"', scene_text(world)))
    return sorted(n for n in names
                  if n.startswith(prefix) and not re.search(r"_s\d+_\d+$", n))


def count_links(world: str, name: str) -> int:
    """回读场景：数一下 `${name}_s*_*` 的 link 数量"""
    return len(re.findall(rf'name: "{re.escape(name)}_s\d+_\d+"',
                          scene_text(world)))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", default=None, help="results/<ts>（默认取最新）")
    ap.add_argument("--world", default="airground_obstacles")
    ap.add_argument("--step", type=float, default=0.06, help="采样间距 m")
    ap.add_argument("--radius", type=float, default=0.025, help="小球半径 m")
    ap.add_argument("--name", default="traj_vis")
    ap.add_argument("--clear", action="store_true", help="只删除已画的轨迹")
    args = ap.parse_args()

    out = gz_service(args.world, "remove", f'name: "{args.name}" type: MODEL',
                     "gz.msgs.Boolean")
    print(f"清理旧的 {args.name}：{out.strip()[:80]}")
    if args.clear:
        return 0

    run_dir = args.run
    if run_dir is None:
        root = os.path.join(HERE, "results")
        # ⚠️ 只认含 capture/plan_land.yaml 的目录：results/ 里还有
        #    `_KEEP_3008_ok` 这类备份目录，ASCII 里 `_`(95) 排在数字(50) 之后，
        #    单纯 sorted()[-1] 会选到它（踩过）。
        cands = sorted(
            d for d in os.listdir(root)
            if os.path.isfile(os.path.join(root, d, "capture", "plan_land.yaml")))
        run_dir = os.path.join("results", cands[-1]) if cands else "results/latest"
    cap = os.path.join(HERE, run_dir, "capture")
    print(f"轨迹目录：{cap}")

    segs = []
    for fname, rgb, label in SEGMENTS:
        path = os.path.join(cap, fname)
        if not os.path.exists(path):
            print(f"  · {label:10s} 跳过（没有 {fname}）")
            continue
        traj = Trajectory.from_yaml(path)
        pts = sample(traj, args.step)
        segs.append((pts, rgb))
        p0, p1 = pts[0], pts[-1]
        print(f"  · {label:10s} {len(pts):3d} 点  "
              f"起点 ENU=({p0[0]:+.2f},{p0[1]:+.2f},{p0[2]:.2f}) → "
              f"终点 ({p1[0]:+.2f},{p1[1]:+.2f},{p1[2]:.2f})")

    if not segs:
        print("✘ 没读到任何轨迹")
        return 2

    sdf = build_sdf(segs, args.radius, args.name)
    tmp = os.path.join(tempfile.gettempdir(), f"{args.name}.sdf")
    with open(tmp, "w", encoding="utf-8") as f:
        f.write(sdf)
    total = sum(len(p) for p, _ in segs)
    print(f"生成 {tmp}（{total} 个小球，{os.path.getsize(tmp) / 1024:.0f} KB）")

    # ⚠️ 三个坑（2026-12-05 全踩过）：
    #    ① `remove` 的 `gz.msgs.Entity` **必须带 `type: MODEL`**，否则 type=NONE
    #       时服务回 true 但根本不删；
    #    ② `remove` 是异步的，删完立刻同名 create 会被静默拒绝（服务依旧回 true）；
    #    ③ `gz model --list` **不列静态模型**，要验证必须查 `/scene/info`。
    #    之前因此叠了三份轨迹（traj_vis / _1 / _2），看上去位置全乱。
    import time as _t
    olds = traj_models(args.world, args.name)
    if olds:
        print(f"发现 {len(olds)} 个旧轨迹模型，逐个删除：{olds}")
    for n in olds:
        gz_service(args.world, "remove", f'name: "{n}" type: MODEL',
                   "gz.msgs.Boolean")
        _t.sleep(0.3)
    _t.sleep(0.5)

    name = args.name
    for attempt in range(1, 4):
        res = gz_service(args.world, "create",
                         f'sdf_filename: "{tmp}" name: "{name}" '
                         f"allow_renaming: false", "gz.msgs.Boolean")
        _t.sleep(0.8)
        got = count_links(args.world, name)
        if got == total:
            print(f"创建结果：✅ 回读校验通过 {got}/{total} 个小球（{name}）")
            print("Gazebo 里应该能看到小球串成的轨迹了"
                  "（GUI 若没刷新，用鼠标拖动一下视角）")
            return 0
        print(f"  尝试 {attempt}：回读 {got}/{total} 个（服务回：{res.strip()[:60]}）")
        _t.sleep(1.0)

    print("✘ 三次都没建成。先单独跑一次 `--clear`，再重试")
    print(f"   现存 traj 模型：{traj_models(args.world, args.name)}")
    return 3


if __name__ == "__main__":
    sys.exit(main())
