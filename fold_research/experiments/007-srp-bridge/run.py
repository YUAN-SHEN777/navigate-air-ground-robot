#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
run.py —— 007-srp-bridge 的唯一入口

    python3 run.py capture              采集（自己起仿真，跑完清理）
    python3 run.py capture --no-launch  复用已在跑的仿真，只发点录制
    python3 run.py check                验收最近一次结果
    python3 run.py plot                 出图
    python3 run.py all                  采集 + 验收 + 出图
    python3 run.py selftest             检查器自检（合成轨迹，不需要仿真）

结果落盘到 `results/<时间戳>/`，并维护 `results/latest` 软链。
退出码：0 全部通过 / 1 判据未达成 / 2 环境错误。

参数默认值全部来自 `config.json`，代码里不留魔法数。
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time
from datetime import datetime

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

CONFIG_PATH = os.path.join(HERE, "config.json")
RESULTS_DIR = os.path.join(HERE, "results")

EXIT_OK = 0
EXIT_CRITERIA = 1
EXIT_ENV = 2


# ============================================================ 基础设施
def load_config() -> dict:
    with open(CONFIG_PATH, "r", encoding="utf-8") as f:
        return json.load(f)


def say(msg: str):
    print(f"\033[1;36m[007]\033[0m {msg}", flush=True)


def warn(msg: str):
    print(f"\033[1;33m[007] 警告：\033[0m{msg}", flush=True)


def fail(msg: str):
    print(f"\033[1;31m[007] 错误：\033[0m{msg}", file=sys.stderr, flush=True)


class EnvError(RuntimeError):
    """环境问题（容器没起、编译没做、时钟不干净…）→ 退出码 2"""


def run(cmd, capture=True, timeout=None, check_rc=False):
    """跑一个宿主命令。cmd 是 list。"""
    p = subprocess.run(cmd, capture_output=capture, text=True, timeout=timeout)
    if check_rc and p.returncode != 0:
        raise EnvError(f"命令失败（rc={p.returncode}）：{' '.join(cmd)}\n"
                       f"{p.stderr or p.stdout}")
    return p


def dex(cfg, cmd: str, timeout=None, user=None) -> str:
    """在容器里跑一条带 ROS 环境的命令，返回 stdout。"""
    c = cfg["container"]
    shell = (f"source {c['ros_setup']} && source {c['install_setup']} && {cmd}")
    full = ["docker", "exec",
            "-e", f"ROS_DOMAIN_ID={c['domain_id']}",
            "-e", f"GZ_PARTITION={c['gz_partition']}",
            "-e", f"ROS_AUTOMATIC_DISCOVERY_RANGE={c['discovery_range']}"]
    if user:
        full += ["-u", user]
    full += [c["name"], "bash", "-lc", shell]
    return run(full, timeout=timeout).stdout


def dex_detached(cfg, cmd: str):
    """在容器里后台跑（用于起仿真、起录制）。"""
    c = cfg["container"]
    full = ["docker", "exec", "-d",
            "-e", f"ROS_DOMAIN_ID={c['domain_id']}",
            "-e", f"GZ_PARTITION={c['gz_partition']}",
            "-e", f"ROS_AUTOMATIC_DISCOVERY_RANGE={c['discovery_range']}",
            c["name"], "bash", "-lc", cmd]
    run(full)


def dex_bare(cfg, cmd: str, timeout=None) -> str:
    """容器里跑不带 ROS 环境的命令（pkill / ps / cp / mkdir）。"""
    c = cfg["container"]
    return run(["docker", "exec", c["name"], "bash", "-lc", cmd],
               timeout=timeout).stdout


def container_running(cfg) -> bool:
    p = run(["docker", "ps", "--format", "{{.Names}}"])
    return cfg["container"]["name"] in p.stdout.split()


# ============================================================ 进程清理
# ⚠️ 两条血泪教训，改这里之前务必读：
#  1) `pkill -f 'gz sim'` 会匹配到【执行它的 shell 自身】（命令行里就含这些字样），
#     结果 shell 把自己 kill 掉 → rc=137、无任何输出。必须用方括号 '[g]z sim'。
#  2) SIGKILL 掉 `ros2 launch` 父进程后，其子节点（ros_gz_bridge 等）会被遗弃继续跑。
#     残留的第二个 ros_gz_bridge 和新桥同时发布 /clock → 时钟不停回跳 →
#     'Detected jump back in time. Clearing TF buffer' 刷屏、TF 全废。
#     所以要杀父也杀各个节点可执行文件；还不行就重启容器。
NODE_PATTERNS = [
    "[g]z sim", "[r]os2 launch", "[p]arameter_bridge", "[r]viz_goal_bridge",
    "[a]ir_ground_nav_container", "[r]og_map_server", "[c]ommand_router",
    "[l]ifecycle_manager", "[t]est_course_markers", "[r]obot_state_publisher",
    "[b]t_navigator", "[p]lanner_server", "[c]ontroller_server",
    "[g]lobal_costmap", "[l]ocal_costmap",
]


def stop_sim(cfg, force_restart_if_dirty=True):
    """停掉仿真与所有节点。清理不干净时重启容器兜底。"""
    pats = " ".join(f"'{p}'" for p in NODE_PATTERNS)
    dex_bare(cfg, f"for p in {pats}; do pkill -9 -f \"$p\" 2>/dev/null; done; sleep 2")
    time.sleep(1)
    # ⚠️ 必须排除 <defunct>：容器的 1 号进程是 `sleep infinity`，它不回收子进程，
    #    于是会积累一堆僵尸。僵尸的 /proc/pid/args 仍保留原名字（`[gz sim] <defunct>`），
    #    直接 grep 'gz sim' 会把僵尸误判成"还在跑"，从而误触发容器重启。
    #    根治办法是 docker run 时加 --init（用 tini 当 1 号进程）。
    alive = dex_bare(
        cfg,
        "ps -eo stat,args | grep -v '<defunct>' | grep -c '[g]z sim' || true").strip()
    try:
        n = int(alive)
    except ValueError:
        n = 0
    if n > 0:
        if not force_restart_if_dirty:
            warn(f"仍有 {n} 个 gz sim 存活（未强制重启容器）")
            return
        warn(f"仍有 {n} 个 gz sim 存活，重启容器兜底")
        run(["docker", "restart", cfg["container"]["name"]])
        time.sleep(5)
    say("仿真进程已清理")


# ============================================================ 采集
def mkdir_container(cfg, cpath: str):
    dex_bare(cfg, f"mkdir -p '{cpath}'")


def wait_odom(cfg) -> float:
    """等 /odom 出数据，返回实测速率。"""
    L = cfg["launch"]
    topic = L["odom_topic"]
    t_end = time.time() + L["odom_wait_s"]
    while time.time() < t_end:
        # ⚠️ `ros2 topic hz` 第一行可能是 WARNING（topic does not appear to be
        #    published yet），所以不能 `head -1` 再匹配，必须在全文里找 average rate
        out = dex(cfg, f"timeout 6 ros2 topic hz {topic} 2>/dev/null", timeout=20)
        m = re.search(r"average rate: ([0-9.]+)", out)
        if m:
            return float(m.group(1))
        time.sleep(L["odom_poll_s"])
    raise EnvError(f"{L['odom_wait_s']} s 内 {topic} 没出数据，仿真没起来")


def check_clock_health(cfg):
    """`/clock` 必须恰好有 1 个发布者，否则轨迹数据不可信。"""
    L = cfg["launch"]
    want = int(L["expected_clock_publishers"])
    retries = int(L["clock_probe_retries"])
    # ⚠️ 两个坑：
    #  1) 容器刚重启后第一次调 ros2 CLI，daemon 冷启动，首个查询可能返回空
    #  2) 更隐蔽：ROS 发现是渐进的，首次查询可能【成功返回但计数为 0】。
    #     如果“只要匹配到数字就不再重试”，就会把 0 当成最终结果误报失败。
    #     所以循环的退出条件必须是“计数达到期望值”，不是“匹配到了”。
    pub = None
    for i in range(retries):
        out = dex(cfg, "ros2 topic info /clock 2>/dev/null", timeout=25)
        m = re.search(r"Publisher count:\s*(\d+)", out)
        if m:
            pub = int(m.group(1))
            if pub == want:
                break
            warn(f"第 {i + 1}/{retries} 次：/clock 发布者 = {pub}（期望 {want}），3 s 后重查")
        else:
            warn(f"第 {i + 1}/{retries} 次：查询 /clock 没返回，3 s 后重试（ros2 daemon 冷启动）")
        time.sleep(3)
    if pub is None:
        raise EnvError("/clock 查询一直返回空，ros2 环境异常")
    if pub != want:
        raise EnvError(
            f"/clock 发布者重试 {retries} 次后仍为 {pub}（期望 {want}）。\n"
            f"  · 少于 {want}：仿真还没完全起来，或桥没启动\n"
            f"  · 多于 {want}：上一轮的孤儿节点残留（SIGKILL ros2 launch 会遗弃子节点）\n"
            f"  最干净的解法：docker restart {cfg['container']['name']}")
    say(f"/clock 发布者 = {pub} ✅")


def start_recording(cfg, topic: str, msg_type: str, cpath: str):
    """后台录话题。

    ⚠️ 必须【显式给出消息类型】。只写 `ros2 topic echo <topic>` 时，如果这个话题
       在仿真刚启动、还没被发布过，ros2 会报
         WARNING: topic [...] does not appear to be published yet
         Could not determine the type for the passed topic
       然后**直接退出**，后面永远录不到东西（文件里只有这两行）。
       显式给类型后就不依赖“先被发布过”这个前提了。
    """
    c = cfg["container"]
    dex_detached(cfg,
        f"source {c['ros_setup']} && source {c['install_setup']} && "
        f"stdbuf -oL ros2 topic echo {topic} {msg_type} > '{cpath}' 2>&1")


def wait_topic_listed(cfg, topic: str, timeout_s: int) -> bool:
    """等话题出现在 `ros2 topic list` 里（不要求已发布）。"""
    t_end = time.time() + timeout_s
    while time.time() < t_end:
        out = dex(cfg, "ros2 topic list 2>/dev/null", timeout=25)
        if any(line.strip() == topic for line in out.splitlines()):
            return True
        time.sleep(3)
    return False


def subscription_count(cfg, topic: str) -> int:
    out = dex(cfg, f"ros2 topic info {topic} 2>/dev/null", timeout=25)
    m = re.search(r"Subscription count:\s*(\d+)", out)
    return int(m.group(1)) if m else -1


def stop_recording(cfg):
    # 方括号避免匹配到执行它的 shell 自身
    dex_bare(cfg, "pkill -9 -f '[t]opic echo /navigation/minco_traj' 2>/dev/null; true")


def count_blocks(path: str) -> int:
    if not os.path.exists(path):
        return 0
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        return sum(1 for line in f if line.startswith("plan_id:"))


def publish_goal(cfg, g: dict) -> str:
    topic = cfg["capture"]["goal_topic"]
    yaml = (f"{{header: {{frame_id: odom}}, pose: {{position: "
            f"{{x: {g['x']}, y: {g['y']}, z: {g['z']}}}, "
            f"orientation: {{x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}}}")
    return dex(cfg, f"ros2 topic pub --once {topic} "
                    f"geometry_msgs/msg/PoseStamped '{yaml}'", timeout=40)


def extract_longest(raw_host: str, out_host: str, start_tol: float = 0.15,
                    expect_land_at_goal: bool | None = None) -> dict:
    """从多条轨迹里挑一条"完整的"：**必须从任务起点出发**，再在其中取最长。

    为什么不是单纯"取最长"（踩过两次坑）：
      ① SRP 边走边重规划，越靠近目标轨迹越短 → 早期版本取"最后一条"只拿到末端微调。
      ② 加了转向约束后，**从半路重规划的残段可能比全程还长**：
         实测同一次采集里 plan_id=1 从 (0,0) 出发 10.95 s，
         而 plan_id=5 从 (1.58,0.07) 出发 17.44 s。
         单纯取最长会选到残段，量出来的曲率/时长完全不可比。
    做法：以第一块轨迹的起点为"任务起点"，只在起点距离 ≤ 最小距离+tol 的块里取最长。

    expect_land_at_goal —— 带速触地目标的必需过滤。实测：发地面目标后
    raw 文件里会混着**上一条空中目标的尾巴**（plan=15, elevated_goal,
    起点 (4.32,-1.68)）和真正的带速触地轨迹（plan=16, airborne_start,
    land_at_goal=True, 起点 (4.64,-1.70)）；两者起点差 0.32 m 就分到
    不同簇，按"最早"会选到前者。靠 land_at_goal 才能选对。
    """
    import yaml as _yaml
    from trajectory import Trajectory

    with open(raw_host, "r", encoding="utf-8", errors="replace") as f:
        txt = f.read()
    blocks = [b for b in re.split(r"(?m)^---\s*$", txt) if "plan_id:" in b]
    if not blocks:
        return {"ok": False, "reason": "原始录制里没有 plan_id 块", "blocks": 0}

    rows = []
    for i, b in enumerate(blocks):
        try:
            d = _yaml.safe_load(b)
            t = Trajectory.from_dict(d)
        except Exception as e:      # noqa: BLE001
            warn(f"第 {i} 块解析失败：{e}")
            continue
        rows.append({"i": i, "text": b, "dur": t.total_duration,
                     "plan_id": d.get("plan_id"),
                     "start": np.asarray(t.position(0.0), dtype=float),
                     "traj": t,
                     "land_at_goal": bool(getattr(t, "land_at_goal", False)),
                     "all_durations": None})
    if not rows:
        return {"ok": False, "reason": "所有块都解析失败", "blocks": len(blocks)}

    if expect_land_at_goal is not None:
        kept = [r for r in rows if r["land_at_goal"] == expect_land_at_goal]
        if not kept:
            return {"ok": False, "blocks": len(rows),
                    "reason": f"没有 land_at_goal={expect_land_at_goal} 的轨迹"}
        say(f"  按 land_at_goal={expect_land_at_goal} 过滤：{len(rows)} → {len(kept)} 块")
        rows = kept

    # 任务起点 = **起点位置的最大簇**，不是"第一块的起点"。
    # 因为录制里可能带着上一轮目标的残留轨迹：实测空中目标的 raw 文件第一块
    # 其实是地面阶段的最后一条（起点 (1.53,-0.98)，1.75 s），而真正的空中轨迹
    # 从 (1.41,-1.65) 出发、连发 3 条。按"第一块"会选错，按"最大簇"才对。
    starts = [r["start"] for r in rows]
    dist = [[float(np.linalg.norm(a[:2] - b[:2])) for b in starts] for a in starts]
    counts = [sum(1 for dd in row if dd <= start_tol) for row in dist]
    top = max(counts)
    seed = min(i for i, c in enumerate(counts) if c == top)   # 并列取最早
    # ⚠️ `r["i"]` 是**过滤前**的块下标，而 `dist[seed]` 只有**过滤后**的长度。
    #    落地段按 land_at_goal 筛掉 1 块后，best["i"] 可能越界
    #    （2026-12-05 实测：2 → 1 块后直接 IndexError 把 capture 打断）。
    #    所以候选里同时带上「过滤后的位置」k。
    cand = [(k, rows[k]) for k, dd in enumerate(dist[seed]) if dd <= start_tol]
    ref = starts[seed]

    # 簇内取**最早发布的那一条**，不取最长也不取最短。
    #
    # 为什么：SRP 发点后会连发多条规划（首条 + 若干次在线重规划），语义上
    # "首条"才是它真正打算执行的。而"取最长"会被优化器的退化解带偏——
    # 实测同一次采集里从 (0,0) 出发有三条：
    #     plan_id=1  11.16 s  均速 0.279 m/s   ← 正常
    #     plan_id=2  41.39 s  均速 0.079 m/s   ← 优化器没收敛的退化解
    #     plan_id=3  11.21 s  均速 0.277 m/s   ← 正常
    # 取最长会选中那条退化解，量出来的时长/曲率完全不可比。
    best_k, best = min(cand, key=lambda kr: kr[1]["i"])

    # 把簇内所有候选连同均速列出来，便于人工核对是否选到了退化解
    def _mean_speed(r) -> float:
        p = np.asarray([r["traj"].position(t)[:2]
                        for t in np.arange(0.0, r["traj"].total_duration, 0.02)])
        path_len = float(np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1)))
        return round(path_len / max(r["traj"].total_duration, 1e-9), 4)

    cluster = [{"plan_id": r["plan_id"], "duration_s": round(r["dur"], 3),
                "mean_speed_mps": _mean_speed(r),
                "start_xy": [round(float(x), 3) for x in r["start"][:2]]}
               for _, r in cand]
    speeds = [c["mean_speed_mps"] for c in cluster]
    chosen_speed = cluster[[c["plan_id"] for c in cluster].index(best["plan_id"])]["mean_speed_mps"]
    # 只有"明显偏离"才算退化（阈值 0.6 倍）。空中轨迹含垂直爬升段，均速天然偏低，
    # 簇内差 15% 是正常的，不该报警。
    if len(cluster) > 1 and chosen_speed < 0.6 * max(speeds):
        warn(f"[plan_id={best['plan_id']}] 选中簇内明显最慢的一条（均速 "
             f"{chosen_speed} m/s，簇内最快 {max(speeds)} m/s）"
             f"——可能是优化器的退化解，请核对 start_pick.cluster")

    with open(out_host, "w", encoding="utf-8") as f:
        f.write(best["text"].lstrip("\n").rstrip() + "\n")

    traj = Trajectory.from_yaml(out_host)
    origin = {"enu": [round(float(x), 4) for x in ref],
              "dist_to_mission_start_m": round(dist[seed][best_k], 4),
              "n_candidates": len(cand), "n_blocks": len(rows),
              "cluster": cluster}
    return {
        "ok": True,
        "blocks": len(rows),
        "chosen_index": best["i"],
        "chosen_plan_id": best["plan_id"],
        "chosen_duration_s": round(best["dur"], 6),
        "shortest_duration_s": round(min(r["dur"] for r in rows), 6),
        "longest_duration_s": round(max(r["dur"] for r in rows), 6),
        "n_pieces": len(traj.pieces),
        "dimensions": sorted({p.dimensions for p in traj.pieces}),
        "modes": sorted({p.mode for p in traj.pieces}),
        "selection_reason": traj.selection_reason,
        "land_at_goal": traj.land_at_goal,
        "start_enu": [round(float(x), 4) for x in traj.position(0.0)],
        "end_enu": [round(float(x), 4) for x in traj.position(traj.total_duration)],
        "start_pick": origin,
        "all_durations": [round(r["dur"], 3) for r in rows],
        "all_starts_xy": [[round(float(x), 3) for x in r["start"][:2]] for r in rows],
    }


def capture(cfg, no_launch: bool, run_dir: str, ts: str) -> dict:
    """返回这次采集的 manifest 片段。环境问题抛 EnvError。"""
    if not container_running(cfg):
        raise EnvError(f"容器 {cfg['container']['name']} 没在运行")

    c = cfg["container"]
    ctr_dir = f"{c['run_root']}/{ts}"
    mkdir_container(cfg, ctr_dir)

    host_root = os.path.expanduser(c["host_run_root"])
    host_dir = os.path.join(host_root, ts)
    # 容器侧目录是 root 建的，宿主写不进去；所以宿主要写的东西一律放 results/。
    plan_dir = os.path.join(run_dir, "capture")
    os.makedirs(plan_dir, exist_ok=True)
    os.makedirs(host_dir, exist_ok=True)

    try:
        if not no_launch:
            stop_sim(cfg)
            log_ctr = f"{ctr_dir}/launch.log"
            say(f"后台启动 {cfg['launch']['entry_script']}")
            # extra_args 用来把带速触地的参数递给 planner（touchdown_h_speed 等）。
            # 不传的话 SRP 只会规划「悬停到点」，终点速度恒为 0。
            extra = " ".join(cfg["launch"].get("extra_args") or [])
            if extra:
                say(f"  额外 launch 参数：{extra}")
            dex_detached(cfg,
                f"source {c['ros_setup']} && cd {c['workspace']} && "
                f"bash {cfg['launch']['entry_script']} "
                f"gui:={'true' if cfg['launch']['gui'] else 'false'} "
                f"rviz:={'true' if cfg['launch']['rviz'] else 'false'} "
                f"{extra} "
                f"> '{log_ctr}' 2>&1")
            rate = wait_odom(cfg)
            say(f"/odom 平均速率 {rate:.1f} Hz")
        else:
            say("--no-launch：复用已在跑的仿真")

        check_clock_health(cfg)

        goal_results = []
        for g in cfg["capture"]["goals"]:
            label = g["label"]
            say(f"═══ 目标 [{label}] ({g['x']}, {g['y']}, {g['z']}) — {g['note']} ═══")
            raw_ctr = f"{ctr_dir}/raw_{label}.yaml"
            raw_host = os.path.join(host_dir, f"raw_{label}.yaml")
            plan_host = os.path.join(plan_dir, f"plan_{label}.yaml")

            dex_bare(cfg, f": > '{raw_ctr}'")

            topic = cfg["capture"]["trajectory_topic"]
            mtype = cfg["capture"]["trajectory_type"]
            if not wait_topic_listed(cfg, topic, 60):
                warn(f"60 s 内 {topic} 未出现在 topic list 中（先显式类型照样能录）")

            # 起录制，并校验订阅真的挂上了；没挂上就重启录制（最多 3 次）
            subs = -1
            for attempt in range(1, 4):
                start_recording(cfg, topic, mtype, raw_ctr)
                time.sleep(4)
                subs = subscription_count(cfg, topic)
                say(f"  录制第 {attempt} 次：订阅者数 = {subs}（应 >= 1）")
                if subs >= 1:
                    break
                stop_recording(cfg)
            if subs < 1:
                raise EnvError(
                    f"录制没连上 {topic}（订阅者 {subs}）。\n"
                    f"  · 看容器内 {raw_ctr} 的前两行，常见是类型/发现问题\n"
                    f"  · 已显式指定类型 {mtype}，所以不该再因类型发现失败")

            n = 0
            for attempt in range(1, int(cfg["capture"]["publish_retries"]) + 1):
                publish_goal(cfg, g)
                time.sleep(int(cfg["capture"]["publish_retry_wait_s"]))
                n = count_blocks(raw_host)
                say(f"  第 {attempt} 次发点后：已录到 {n} 条轨迹")
                if n >= 1:
                    break
            if n == 0:
                stop_recording(cfg)
                goal_results.append({"label": label, "ok": False,
                                     "reason": "发点后一条轨迹都没录到"})
                continue

            t_end = time.time() + int(cfg["capture"]["settle_s"])
            while time.time() < t_end:
                time.sleep(5)
                cur = count_blocks(raw_host)
                say(f"    轨迹条数 {cur}")
                if cur > n:
                    n = cur
                if time.time() >= t_end - int(cfg["capture"]["settle_s"]) / 2 and n >= 1:
                    break

            stop_recording(cfg)
            time.sleep(1)

            info = extract_longest(raw_host, plan_host,
                                   expect_land_at_goal=g.get("expect_land_at_goal"))
            info["label"] = label
            info["raw_blocks"] = count_blocks(raw_host)
            goal_results.append(info)
            if info.get("ok"):
                say(f"  选取 plan_id={info['chosen_plan_id']} "
                    f"{info['chosen_duration_s']:.3f}s {info['n_pieces']}段 "
                    f"维数={info['dimensions']}（共 {info['blocks']} 块）")
            time.sleep(int(cfg["capture"]["between_goals_s"]))

        # 容器侧 run 目录是 ~/srp_work 的 bind mount，文件已经同时出现在宿主上，
        # 不需要再 cp 一次（早先误写了个“拷到自身”的无意义操作）。
        return {"goals": goal_results}
    finally:
        stop_recording(cfg)
        if not no_launch:
            stop_sim(cfg)


# ============================================================ 主流程
def new_run_dir() -> tuple[str, str]:
    ts = datetime.now().strftime("%Y-%m-%d_%H%M%S")
    d = os.path.join(RESULTS_DIR, ts)
    os.makedirs(d, exist_ok=True)
    return ts, d


def update_latest(run_dir: str):
    link = os.path.join(RESULTS_DIR, "latest")
    if os.path.islink(link) or os.path.exists(link):
        if os.path.islink(link):
            os.unlink(link)
        else:
            shutil.rmtree(link)
    os.symlink(os.path.basename(run_dir), link)


def resolve_run_dir(arg: str | None) -> str:
    if arg:
        return arg if os.path.isabs(arg) else os.path.join(HERE, arg)
    if not os.path.isdir(RESULTS_DIR):
        raise EnvError("results/ 目录不存在，先跑 run.py capture")
    latest = os.path.join(RESULTS_DIR, "latest")
    if os.path.islink(latest):
        return os.path.realpath(latest)
    subs = sorted(d for d in os.listdir(RESULTS_DIR)
                  if os.path.isdir(os.path.join(RESULTS_DIR, d)) and d != "latest")
    if not subs:
        raise EnvError("results/ 下还没有任何运行结果，先跑 run.py capture")
    return os.path.join(RESULTS_DIR, subs[-1])


def copy_capture_from_container(cfg, ts: str, run_dir: str) -> list[str]:
    """把容器侧 /work/srp_runs/<ts>/ 下的原始文件搬到 results/<ts>/capture/。

    只搬容器产出的 raw_*.yaml 与 *.log；plan_*.yaml 是宿主自己提取的，已在目标位置。
    容器侧目录属 root，宿主只能读不能写，所以别往那边写任何东西。
    """
    host_root = os.path.expanduser(cfg["container"]["host_run_root"])
    src = os.path.join(host_root, ts)
    dst = os.path.join(run_dir, "capture")
    os.makedirs(dst, exist_ok=True)
    if not os.path.isdir(src):
        warn(f"容器侧目录不存在：{src}")
        return []
    moved = []
    for name in os.listdir(src):
        if name.startswith("plan_"):
            continue
        if not name.endswith((".yaml", ".log", ".csv")):
            continue
        target = os.path.join(dst, name)
        if os.path.exists(target):
            continue
        shutil.copy2(os.path.join(src, name), target)
        moved.append(name)
    return sorted(moved)


def do_selftest(cfg) -> int:
    import traj_check
    ok = traj_check.selftest(tol_pos=cfg["check"]["tol_pos_m"],
                             tol_vel=cfg["check"]["tol_vel_mps"],
                             tol_time=cfg["check"]["tol_time_s"])
    return EXIT_OK if ok else EXIT_CRITERIA


def do_check(cfg, run_dir: str) -> tuple[int, dict]:
    import traj_check
    from trajectory import Trajectory

    ck = cfg["check"]
    cap = os.path.join(run_dir, "capture")
    plans = sorted(f for f in os.listdir(cap) if f.startswith("plan_") and f.endswith(".yaml")) \
        if os.path.isdir(cap) else []
    if not plans:
        raise EnvError(f"{cap} 下没有 plan_*.yaml，先跑 capture")

    out_dir = os.path.join(run_dir, "check")
    os.makedirs(out_dir, exist_ok=True)

    goal_cfg = {g["label"]: g for g in cfg["capture"]["goals"]}
    summary = {"run_dir": run_dir, "goals": {}, "all_ok": True}

    for fn in plans:
        label = fn[len("plan_"):-len(".yaml")]
        path = os.path.join(cap, fn)
        say(f"═══ 验收 [{label}] {fn} ═══")
        traj = Trajectory.from_yaml(path)
        print(traj.summary())

        res = traj_check.run_checks(
            traj,
            tol_pos=ck["tol_pos_m"], tol_vel=ck["tol_vel_mps"],
            tol_time=ck["tol_time_s"], tol_acc=ck["tol_acc_mps2"],
            expect_goal=goal_cfg.get(label),
            scene=cfg["scene"], end_speed_tol=ck["end_speed_tol_mps"],
            ground_fixed_z=ck["expect_ground_fixed_z_m"],
            ground_fixed_z_tol=ck["ground_fixed_z_tol_m"],
        )
        traj_check.print_report(res)

        csv_path = os.path.join(out_dir, f"{label}_ned.csv")
        traj_check.write_csv(traj, csv_path, ck["csv_dt_s"])
        with open(os.path.join(out_dir, f"{label}.json"), "w", encoding="utf-8") as f:
            json.dump(res, f, ensure_ascii=False, indent=2)

        summary["goals"][label] = {
            "ok": res["ok"],
            "plan_id": traj.plan_id,
            "n_pieces": len(traj.pieces),
            "duration_s": round(traj.total_duration, 4),
            "dimensions": sorted({p.dimensions for p in traj.pieces}),
            "failed": [it["name"] for it in res["items"] if not it["ok"]],
        }
        summary["all_ok"] = summary["all_ok"] and res["ok"]

    with open(os.path.join(run_dir, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)

    say(f"总结：{'✅ 全部通过' if summary['all_ok'] else '❌ 有未通过项'}")
    return (EXIT_OK if summary["all_ok"] else EXIT_CRITERIA), summary


def do_plot(cfg, run_dir: str) -> int:
    import plot_traj
    cap = os.path.join(run_dir, "capture")
    g = os.path.join(cap, "plan_ground.yaml")
    a = os.path.join(cap, "plan_air.yaml")
    if not (os.path.exists(g) and os.path.exists(a)):
        raise EnvError("需要 plan_ground.yaml 与 plan_air.yaml 才能出图")
    out = os.path.join(run_dir, "srp_traj.png")
    plot_traj.make_plots(g, a, out, cfg)
    return EXIT_OK


def _align_for(cfg, traj):
    """根据 config.bridge.align 为某条轨迹构造坐标对齐"""
    import srp_bridge
    a = cfg["bridge"]["align"]
    origin = (traj.position(a["t0_s"]) if a.get("origin") == "trajectory_start"
              else np.asarray(a.get("origin_enu") or [0.0, 0.0, 0.0], dtype=float))
    return srp_bridge.Align(origin_enu=origin,
                            yaw_offset=math.radians(float(a.get("yaw_offset_deg", 0.0))),
                            t0=float(a.get("t0_s", 0.0)))


def _build_stream(cfg, traj):
    """按 config.bridge 构造指令流（bridge 与 track 共用，保证一致性）"""
    import srp_bridge
    b = cfg["bridge"]
    align = _align_for(cfg, traj)
    return srp_bridge.build_stream(
        traj, ctrl_hz=b["ctrl_hz"], align=align,
        yaw_min_speed=b["yaw_min_speed_mps"],
        yaw_rate_max=b["yaw_rate_max_rad_s"],
        yaw_plan=b.get("yaw_plan")), align


def do_bridge(cfg, run_dir: str, only: str | None = None) -> int:
    """Stage 3：把轨迹展开成 PX4 指令流并离线验收（不连 PX4、不启仿真）"""
    import srp_bridge
    from trajectory import Trajectory

    b = cfg["bridge"]
    cap = os.path.join(run_dir, "capture")
    plans = sorted(f for f in os.listdir(cap)
                   if f.startswith("plan_") and f.endswith(".yaml")) if os.path.isdir(cap) else []
    if only:
        plans = [p for p in plans if p == f"plan_{only}.yaml"]
    if not plans:
        raise EnvError(f"{cap} 下没有匹配的 plan_*.yaml，先跑 capture")

    out_dir = os.path.join(run_dir, "bridge")
    os.makedirs(out_dir, exist_ok=True)

    def make_align(traj) -> "srp_bridge.Align":
        return _align_for(cfg, traj)

    summary = {"run_dir": run_dir, "goals": {}, "all_ok": True}
    for fn in plans:
        label = fn[len("plan_"):-len(".yaml")]
        path = os.path.join(cap, fn)
        say(f"═══ 桥接 [{label}] {fn} ═══")
        traj = Trajectory.from_yaml(path)
        align = make_align(traj)
        print(f"  对齐：{align}")

        stream = srp_bridge.build_stream(
            traj, ctrl_hz=b["ctrl_hz"], align=align,
            yaw_min_speed=b["yaw_min_speed_mps"],
            yaw_rate_max=b["yaw_rate_max_rad_s"],
            yaw_plan=b.get("yaw_plan"))
        m = stream["meta"]
        say(f"  {m['n_samples']} 帧 @ {b['ctrl_hz']} Hz，"
            f"执行源切换 {len(stream['switches'])} 处")
        for sw in stream["switches"]:
            say(f"    {sw['from']}→{sw['to']} @ t={sw['t']:.2f}s "
                f"高度 {sw['height_m']:.3f} m 速度 {sw['speed_mps']:.3f} m/s")

        csv_path = os.path.join(out_dir, f"stream_{label}.csv")
        srp_bridge.write_stream_csv(stream, csv_path)
        # 回采一致性：从磁盘读回来再和解析轨迹比一遍
        back = srp_bridge.read_stream_csv(csv_path)
        rt = srp_bridge.roundtrip_error(back, traj, align)

        res = srp_bridge.check_stream(
            stream, traj, ctrl_hz=b["ctrl_hz"],
            v_max=b["px4_v_max_mps"], a_max=b["px4_a_max_mps2"],
            yaw_rate_max=b["yaw_rate_max_rad_s"],
            tol_roundtrip_m=b["tol_roundtrip_m"], align=align,
            csv_roundtrip_error=rt)

        print("\n" + "=" * 78)
        print(f"桥接验收判据 [{label}]")
        print("=" * 78)
        for it in res["items"]:
            print(f"  {'✅' if it['ok'] else '❌'} {it['name']:<22}{it['detail']}")
        print("-" * 78)
        print(f"  {'✅ 全部通过' if res['ok'] else '❌ 有未通过项'}")
        for n in res["notes"]:
            print(f"  ⚠️ {n}")

        # 预览样例：preview_steps 步 @ ctrl_hz（默认 60 步 @50 Hz = 1.2 s 前瞻）
        k0 = min(len(stream["rows"]) // 2, max(0, len(stream["rows"]) - 1))
        pv = srp_bridge.preview(stream, k0, b["preview_steps"])
        _pv_dt = 1.0 / float(b["ctrl_hz"])
        print(f"\n  {len(pv)} 步预览样例（t={stream['rows'][k0]['t']:.2f}s 起，"
              f"每步 {_pv_dt:.3f}s，共 {len(pv) * _pv_dt:.1f}s）：")
        for r in pv[:3]:
            p, v = r["p_ned"], r["v_ned"]
            print(f"    t={r['t']:.2f}s  NED p=({p[0]:+.3f},{p[1]:+.3f},{p[2]:+.3f}) "
                  f"v=({v[0]:+.3f},{v[1]:+.3f},{v[2]:+.3f}) "
                  f"yaw={math.degrees(r['yaw_ned']):+.1f}° [{r['executor']}]")
        if len(pv) > 3:
            print(f"    … 共 {len(pv)} 步")

        with open(os.path.join(out_dir, f"bridge_{label}.json"), "w", encoding="utf-8") as f:
            json.dump({**res, "align": repr(align),
                       "preview_example": [
                           {"t": r["t"],
                            "p_ned": [round(float(x), 4) for x in r["p_ned"]],
                            "v_ned": [round(float(x), 4) for x in r["v_ned"]],
                            "executor": r["executor"]} for r in pv]},
                      f, ensure_ascii=False, indent=2)

        summary["goals"][label] = {
            "ok": res["ok"],
            "ctrl_hz": b["ctrl_hz"],
            "n_samples": m["n_samples"],
            "executor_switches": stream["switches"],
            "max_speed_mps": res["metrics"]["max_speed_mps"],
            "max_acc_mps2": res["metrics"]["max_acc_mps2"],
            "failed": [it["name"] for it in res["items"] if not it["ok"]],
        }
        summary["all_ok"] = summary["all_ok"] and res["ok"]

    with open(os.path.join(out_dir, "bridge_summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)

    say(f"桥接总结：{'✅ 全部通过' if summary['all_ok'] else '❌ 有未通过项'}")
    return EXIT_OK if summary["all_ok"] else EXIT_CRITERIA


def do_touchdown(cfg, run_dir: str, landing=None) -> int:
    """Stage 4a：生成「带速触地」末段并离线验收（不启仿真）。

    SRP 的空中轨迹终点是悬停在目标航路点（速度 0，且末段高度单调上升），
    所以必须自己造一段斜向下降，把 P4 的两个触地指标做出来：
      水平 0.36 m/s、法向 ≤0.08 m/s。
    """
    import csv
    import touchdown as td_mod
    from trajectory import Trajectory

    tdc = dict(cfg.get("touchdown") or {})
    if not tdc.get("enabled", False):
        raise EnvError("config.touchdown.enabled = false，先打开")
    if landing is not None:
        tdc["landing_point"] = [float(landing[0]), float(landing[1])]
        say(f"落点由命令行指定：ENU({landing[0]:.2f}, {landing[1]:.2f})")

    plan = os.path.join(run_dir, "capture", "plan_air.yaml")
    if not os.path.exists(plan):
        raise EnvError(f"找不到 {plan}，先跑 capture")

    traj = Trajectory.from_yaml(plan)
    T_end = traj.total_duration
    p_end = np.asarray(traj.position(T_end), dtype=float)
    v_end = np.asarray(traj.velocity(T_end), dtype=float)

    # 末段航向：往回扫，取第一个水平速度超过阈值的样本
    vmin = float(cfg["bridge"]["yaw_min_speed_mps"])
    course = None
    for tt in np.linspace(T_end, 0.0, 400):
        vv = np.asarray(traj.velocity(tt), dtype=float)
        if float(np.hypot(vv[0], vv[1])) > vmin:
            course = math.atan2(vv[1], vv[0])
            break
    if course is None:
        raise EnvError("整条轨迹的水平速度都低于阈值，无法确定末段航向")

    say(f"空中轨迹终点 ENU={np.round(p_end, 3).tolist()}，速度 "
        f"{np.round(np.linalg.norm(v_end), 4):.4f} m/s，末段航向 "
        f"{math.degrees(course):+.1f}°")
    if float(np.linalg.norm(v_end[:2])) > 0.05:
        warn("轨迹终点水平速度不为 0，落地段从静止起步会造成速度跳变")

    res = td_mod.plan_touchdown(p_end, v_end, course, tdc)
    chk = td_mod.check_touchdown(res["pieces"], tdc)

    out_dir = os.path.join(run_dir, "touchdown")
    os.makedirs(out_dir, exist_ok=True)

    print("\n" + "=" * 78)
    for it in chk["items"]:
        print(f"  {'✅' if it['ok'] else '❌'} {it['name']:26s} {it['detail']}")
    print("=" * 78)

    # 输出剖面表
    print(f"\n{'t(s)':>7} {'x':>8} {'y':>8} {'z':>7} {'v_h':>7} {'v_z':>7} {'区段':>8}")
    dt = 1.0 / float(cfg["bridge"]["ctrl_hz"])
    rows = td_mod.sample(res["pieces"], dt)
    t_acc = 0.0
    printed = 0
    for i, r in enumerate(rows):
        p, v = r["p_enu"], r["v_enu"]
        seg = "下降主体" if i * dt < res["pieces"][0].duration else "触地缓冲"
        if i % max(1, int(len(rows) / 12)) == 0 or i == len(rows) - 1:
            print(f"{r['t']:7.2f} {p[0]:8.3f} {p[1]:8.3f} {p[2]:7.3f} "
                  f"{np.hypot(v[0], v[1]):7.3f} {v[2]:7.3f} {seg:>8s}")
            printed += 1

    # 写 CSV（NED，可直接喂 PX4；同时留 ENU 原始值）
    csv_path = os.path.join(out_dir, "td_stream.csv")
    with open(csv_path, "w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "piece", "px", "py", "pz", "vx", "vy", "vz",
                    "ax", "ay", "az", "p_n", "p_e", "p_d", "v_n", "v_e", "v_d",
                    "a_n", "a_e", "a_d"])
        for r in rows:
            p, v, a = r["p_enu"], r["v_enu"], r["a_enu"]
            pn, pe, pd = Trajectory.enu_to_ned(p)
            vn, ve, vd = Trajectory.enu_to_ned(v)
            an, ae, ad = Trajectory.enu_to_ned(a)
            w.writerow([f"{r['t']:.4f}", "", f"{p[0]:.6f}", f"{p[1]:.6f}", f"{p[2]:.6f}",
                        f"{v[0]:.6f}", f"{v[1]:.6f}", f"{v[2]:.6f}",
                        f"{a[0]:.6f}", f"{a[1]:.6f}", f"{a[2]:.6f}",
                        f"{pn:.6f}", f"{pe:.6f}", f"{pd:.6f}",
                        f"{vn:.6f}", f"{ve:.6f}", f"{vd:.6f}",
                        f"{an:.6f}", f"{ae:.6f}", f"{ad:.6f}"])

    out = {
        "ok": chk["ok"],
        "meta": res["meta"],
        "criteria": chk["items"],
        "n_samples": len(rows),
        "source_plan": os.path.basename(plan),
        "source_end_enu": [round(float(x), 4) for x in p_end],
        "course_enu_deg": round(math.degrees(course), 2),
    }
    with open(os.path.join(out_dir, "touchdown.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=2)

    say(f"落点 ENU={res['meta']['landing_enu']}，下降 "
        f"{res['meta']['descent_span_a_m'] + res['meta']['descent_span_b_m']:.3f} m，"
        f"水平 {res['meta']['horizontal_distance_m']:.3f} m，"
        f"时长 {res['meta']['duration_s']} s")
    say(f"已写出 {csv_path}（{len(rows)} 帧）与 touchdown.json")
    say(f"Stage 4a 总结：{'✅ 全部通过' if chk['ok'] else '❌ 有未通过项'}")
    return EXIT_OK if chk["ok"] else EXIT_CRITERIA


def do_land(cfg, run_dir: str, alt: float | None, no_launch: bool,
            skip_air: bool = False) -> int:
    """Stage 4b：执行 SRP 规划的「悬停 → 巡航 → 斜向进近 → 带速触地」完整轨迹。

    与旧版的根本区别：**不再调 touchdown.py 另拼一段多项式**。capture 阶段
    已经通过 `touchdown_h_speed` 让 SRP 把触地速度写进 MINCO 的终端边界条件
    （`optimizer.cpp` 里的 `tail.col(1)`），所以这里直接执行一条
    `plan_land.yaml` 就够了 —— 从悬停出发到触地是一条连续的、最小加加速度
    的轨迹，不存在拼接点的「减速到 0 再加速」能量损失。

    垂直方向必须用 `alt_mode="absolute"`：这条轨迹的末端**就是地面**
    （0.095 m），若沿用相对对齐会被接管点高度带偏，永远触不了地。
    """
    import csv
    import px4_track
    from trajectory import Trajectory

    t = cfg["track"]
    tdc = dict(cfg.get("touchdown") or {})
    if skip_air:
        say("--skip-air 已废弃：plan_land.yaml 本身就是「悬停→触地」的完整轨迹")

    plan = os.path.join(run_dir, "capture", "plan_land.yaml")
    if not os.path.exists(plan):
        raise EnvError(f"找不到 {plan}；先跑 capture（capture.goals 里要有 land 目标）")
    traj = Trajectory.from_yaml(plan)
    if not traj.land_at_goal:
        raise EnvError(
            "plan_land.yaml 的 land_at_goal=false —— SRP 没把它当降落轨迹。\n"
            "  · 检查 config.launch.extra_args 里有没有 touchdown_h_speed:=0.36\n"
            "  · 再确认 capture 时机器人是**悬在空中**时才发的 land 目标")
    T = traj.total_duration
    p_end = np.asarray(traj.position(T), dtype=float)
    v_end = np.asarray(traj.velocity(T), dtype=float)
    say(f"带速触地轨迹 {T:.3f} s / {len(traj.pieces)} 段；"
        f"终点 ENU={np.round(p_end, 3)} 速度={np.round(v_end, 3)}")

    stream, align = _build_stream(cfg, traj)
    rows = stream["rows"]
    say(f"指令流 {len(rows)} 帧 @ {cfg['bridge']['ctrl_hz']} Hz")

    out_dir = os.path.join(run_dir, "land")
    os.makedirs(out_dir, exist_ok=True)
    sitl_dir = os.path.normpath(os.path.join(HERE, t["sitl_cwd"]))
    sitl_log = os.path.join(out_dir, "sitl.log")
    proc = None
    tracker = None
    try:
        if not no_launch:
            say("清理残留 PX4 / Gazebo")
            subprocess.run(["bash", os.path.join(sitl_dir, "scripts", "stop.sh")],
                           capture_output=True, text=True)
            say("启动 SITL")
            with open(sitl_log, "w", encoding="utf-8") as lf:
                proc = subprocess.Popen(
                    ["bash", os.path.join(sitl_dir, "scripts", "run_sitl.sh")],
                    cwd=sitl_dir, stdout=lf, stderr=subprocess.STDOUT,
                    start_new_session=True)

        tracker = px4_track.Px4Tracker(port=t["port"], local=t["local"],
                                      type_mask=int(t.get("type_mask", 2048)))
        if not tracker.wait_ready(timeout=float(t["wait_ready_s"])):
            raise EnvError(f"{t['wait_ready_s']} s 内没等到 SITL 就绪")
        tracker.stream_interval()
        say("SITL 已就绪")

        # ---- 地面驱动参数：每次运行显式写死 ----
        # ⚠️ 当前装到 PX4 的 `4030_gz_airground` 里**一条 GD_ 参数都没有**
        #    （grep 实测为空），所以这些值只可能来自 module.yaml 默认值，
        #    或者上一次运行 PARAM_SET 后落盘的 parameters.bson。
        #    009 曾把 GD_YAW_GAIN 改成 5.0 —— 一旦落盘就会一直生效，
        #    且 ground_drive.cpp 头注释已把「GD_YAW_GAIN 1.5→5.0」列为
        #    实测无效的手段。这里统一复位，保证每次跑的初值一致。
        for _k, _v in (("GD_YAW_GAIN", 1.5), ("GD_TURN_SLOW", 1.0),
                       ("GD_MAX_SPEED", 1.2), ("GD_MAX_OMEGA", 2400.0),
                       ("GD_STICK_DZ", 0.15)):
            tracker.mav.set_param(_k, _v)
        tracker.mav.pump(0.8)
        say("地面驱动参数已复位：GD_YAW_GAIN=1.5  GD_TURN_SLOW=1.0  "
            "GD_MAX_SPEED=1.2  GD_MAX_OMEGA=2400  GD_STICK_DZ=0.15")

        # 起飞到轨迹起点略高一点：接管后先自然下降到轨迹起点高度，
        # 避免一上来就要求「往上爬」而触发位置环的大加速度。
        # ⚠️ 必须用**起点**高度：009 之前写成 `p_end[2] + 0.3`（终点=地面
        #    0.095 → 0.395 m），于是先爬到 0.4 m 再被位置环硬拉到 1.49 m。
        #    现在折展也在这之后做，0.4 m 高度折展太贴近地面。
        p_start = np.asarray(traj.position(0.0), dtype=float)
        take_alt = float(alt if alt is not None
                         else max(float(p_start[2]), float(p_end[2])) + 0.3)
        tracker.takeoff(take_alt)
        tracker.switch_offboard()

        # ---- 折展到地面构型（必须在进近之前）----
        # 34° 时轮子比桨位（0°）低 4.3 cm，机身站立高度、SRP 的 ground_z=0.095
        # 都是按这个构型标的。
        # ⚠️ 009 之前这里漏发了 `187 param7=1`，摆臂一直停在 0°（airframe 的
        #    `SIM_GZ_SV_DIS1=0`），实测地面段只有 3~5 °/s。
        #    2026-12-05 A/B（arm_steer_ab.py）：0° → 3.12 °/s，34° → 29.85 °/s。
        fold_deg = float(tdc.get("fold_deg", 34.0))
        if fold_deg > 0.0:
            tracker.fold_arm(
                fold_deg,
                ramp_s=float(tdc.get("fold_ramp_s", 0.7)),
                hold_s=float(tdc.get("fold_hold_s", 3.5)))

        hov = tracker.hover_check(float(t["pre_hover_s"]),
                                  float(t["pre_hover_tol_m"]))
        if not hov["ok"]:
            raise EnvError(f"Offboard 下无法保高（漂移 {hov['drift_m']} m）")

        say("开始执行完整 MINCO 轨迹（悬停 → 斜向进近 → 带速触地）")
        log = tracker.track(
            rows, rate_hz=float(t["rate_hz"]),
            err_abort_m=float(t["err_abort_m"]),
            abort_persist_s=float(t["abort_persist_s"]),
            max_duration_s=None,
            alt_mode="absolute",          # 轨迹末端就是地面，必须用绝对高度
            # rows 是相对起点坐标，absolute 需要轨迹起点的 ENU 高度做基准
            alt_origin=float(align.origin_enu[2]),
            switch_lead_s=float(tdc.get("switch_lead_s", 0.25)),
            ground_alt=float(tdc.get("px4_ground_alt_m", 0.03)))
        res = getattr(tracker, "touchdown_result", {}) or {}

        # ---- 地面接管验证：真的驱动轮子 ----
        # 切进 AUTO.EXTERNAL1 只是「交出了控制权」，不等于轮子会转。
        # ⚠️ ground_drive 的 driveWheels() 只认 manual_control_setpoint；
        #    接地瞬间没有摇杆输入会把轮子锁死（001 里"触地后轮子不转"就是这个）。
        #    MavBackend.mc_fwd 非 None 时，poll() 每拍补一条 MANUAL_CONTROL
        #    （x = mc_fwd×1000，z = 500 中位），模块的 fwd = pitch + throttle。
        drive_ok = False
        drive_dist = 0.0
        drive_head = 0.0
        drive_v = 0.0
        drive_err = float("nan")
        drive_t = 0.0
        drive_log = []
        if res.get("touched"):
            # 地面段：**两阶段 bang-bang**（原地满舵转 → 直行）。
            #
            # 为什么不做「边走边修」的连续纯跟踪 —— 2026-12-05 实测的
            # 摩擦圆（friction circle）曲线（摆臂 34°、fwd=0.5、4 s）：
            #     舵量 0.20 → 偏航  8.0 °/s，前进 0.418 m/s，半径 2.98 m
            #     舵量 0.40 → 偏航 13.1 °/s，前进 0.256 m/s，半径 1.12 m
            #     舵量 0.60 → 偏航 22.5 °/s，前进 0.111 m/s，半径 0.28 m
            #     舵量 0.80 → 偏航 26.7 °/s，前进 0.040 m/s，半径 0.09 m
            #     舵量 1.00 → 偏航 30.2 °/s，前进 −0.018 m/s（纯原地搓转）
            # ⇒ 抓地力是**固定预算**，yaw 占多少，纵向就少多少。
            #   满舵时纵向精确为 0（不是 GD_TURN_SLOW 干的 —— 把
            #   GD_TURN_SLOW 从 1.0 调到 0.0，前进量仍是 0，实测过）。
            # ⇒ 所以「边走边修」只能用小舵量，转弯半径 ≥0.28 m；
            #   而这里需要的是**大角度对准**（航向差可达 80°+，
            #   对应半径 <0.05 m），小舵量根本给不了。
            # ⇒ 先原地满舵转到位（30 °/s，转 80° 只要 2.6 s）、再直行，
            #   比连续控制更快也更稳。
            from drive_controller import McBackend, GD_YAW_GAIN
            off = tdc.get("ground_target_offset") or [0.0, -1.0]
            p0 = (float(tracker.mav.n), float(tracker.mav.e))
            yaw0 = float(tracker.mav.psi)
            tgt_n = p0[0] + float(off[1])      # ENU y(北) → NED n
            tgt_e = p0[1] + float(off[0])      # ENU x(东) → NED e
            psi_want = math.atan2(tgt_e - p0[1], tgt_n - p0[0])
            say(f"地面两阶段：从 ({p0[0]:+.2f}, {p0[1]:+.2f}) 去 "
                f"({tgt_n:+.2f}, {tgt_e:+.2f})，目标航向 "
                f"{math.degrees(psi_want):+.1f}°（当前 {math.degrees(yaw0):+.1f}°）")
            tracker.mav.mc_aux2 = 1.0
            # 不碰 GD_YAW_GAIN：1.5 是 module.yaml 默认值，满舵就对应
            # w_cmd = 1.5 rad/s。之前设成 5.0 是错的（ground_drive.cpp 头注释
            # 已列为「实测无效手段」，且 2026-12-05 A/B 证明变量是摆臂角）。
            tracker.mav.pump(0.6)
            mc = McBackend(tracker.mav)
            t_d0 = time.time()
            tol_psi = math.radians(float(tdc.get("ground_psi_tol_deg", 6.0)))
            tol_arr = float(tdc.get("ground_arrive_m", 0.30))
            tmo = float(tdc.get("ground_timeout_s", 40.0))
            phase = "turn"
            try:
                # ---- 阶段 1：原地满舵转到目标航向 ----
                while time.time() - t_d0 < tmo * 0.6:
                    tracker.mav.poll()
                    err_psi = px4_track.wrap_pi(psi_want - float(tracker.mav.psi))
                    drive_log.append({
                        "t": time.time() - t_d0, "n": float(tracker.mav.n),
                        "e": float(tracker.mav.e), "psi": float(tracker.mav.psi),
                        "v": 0.0, "w": math.copysign(1.0, err_psi)
                        if abs(err_psi) > tol_psi else 0.0,
                        "remain": math.hypot(tgt_n - tracker.mav.n,
                                             tgt_e - tracker.mav.e)})
                    if abs(err_psi) <= tol_psi:
                        break
                    mc.send(0.0, math.copysign(GD_YAW_GAIN, err_psi))  # 满舵
                    time.sleep(0.05)
                t_turn = time.time() - t_d0
                # ---- 阶段 2：直行到目标 ----
                phase = "drive"
                d_tot = math.hypot(tgt_n - p0[0], tgt_e - p0[1])
                dir_n = (tgt_n - p0[0]) / max(d_tot, 1e-6)
                dir_e = (tgt_e - p0[1]) / max(d_tot, 1e-6)
                while time.time() - t_d0 < tmo:
                    tracker.mav.poll()
                    dn = float(tracker.mav.n) - p0[0]
                    de = float(tracker.mav.e) - p0[1]
                    prog = dn * dir_n + de * dir_e
                    drive_log.append({
                        "t": time.time() - t_d0, "n": float(tracker.mav.n),
                        "e": float(tracker.mav.e), "psi": float(tracker.mav.psi),
                        "v": float(tdc.get("ground_drive_speed", 0.5)),
                        "w": 0.0, "remain": d_tot - prog})
                    if prog >= d_tot - tol_arr:
                        break
                    mc.send(float(tdc.get("ground_drive_speed", 0.5)), 0.0)
                    time.sleep(0.05)
            except Exception as e:                    # noqa: BLE001
                warn(f"地面段异常：{e}")
            finally:
                tracker.mav.mc_fwd = None
                tracker.mav.mc_steer = 0.0
                tracker.mav.mc_aux2 = 0.0
                tracker.mav.pump(0.4)
            drive_t = time.time() - t_d0
            p1 = (float(tracker.mav.n), float(tracker.mav.e))
            drive_err = math.hypot(p1[0] - tgt_n, p1[1] - tgt_e)
            drive_dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            drive_head = abs(math.degrees(
                px4_track.wrap_pi(float(tracker.mav.psi) - yaw0)))
            drive_v = drive_dist / max(drive_t, 1e-6)
            arrived = drive_err <= tol_arr
            drive_ok = arrived
            say(f"  阶段1 转向 {t_turn:.1f} s；总 {drive_t:.1f} s，"
                f"位移 {drive_dist:.3f} m，终点误差 {drive_err:.3f} m"
                f"（要求 ≤{tol_arr}），航向变化 {drive_head:.1f}°")

        if tracker.mav.armed:
            say(f"保持 armed（地面驱动需要电机通电），alt={tracker.altitude():.2f} m")
        else:
            say("已上锁")

        # ---- 验收 ----
        items = []
        tdh = res.get("touchdown") or {}
        v_h_t = float(tdh.get("h", 0.0))
        v_z_t = float(tdh.get("vz", 0.0))
        want_h = float(tdc.get("target_h_speed_mps", 0.36))
        tol_h = float(tdc.get("touchdown_h_speed_tol_mps", 0.05))
        want_n = float(tdc.get("max_normal_speed_mps", 0.08))

        def add(ok, name, detail):
            items.append({"ok": bool(ok), "name": name, "detail": detail})

        add(bool(res.get("touched")), "① 检测到触地",
            "是" if res.get("touched") else "否（超时未触地）")
        add(bool(res.get("switched")), "② 触地前已切地面档",
            "是" if res.get("switched") else "否")
        add(abs(v_h_t - want_h) <= tol_h, "③ 触地水平速度",
            f"{v_h_t:.3f} m/s（目标 {want_h}±{tol_h}）")
        add(v_z_t <= 0.0 and abs(v_z_t) <= want_n + 1e-3, "④ 触地法向速度",
            f"{v_z_t:+.3f} m/s（要求 −{want_n} ≤ v ≤ 0）")
        add(drive_ok, "⑤ 地面闭环（开到指定点）",
            f"终点误差 {drive_err:.3f} m（要求 ≤{float(tdc.get('ground_arrive_m', 0.30))}）"
            f"，行驶 {drive_dist:.3f} m / {drive_t:.1f} s，航向偏 {drive_head:.1f}°")

        print("\n" + "=" * 74)
        for it in items:
            print(f"  {'✅' if it['ok'] else '❌'} {it['name']:22s} {it['detail']}")
        ok = all(it["ok"] for it in items)
        print("=" * 74)
        say(f"Stage 4b 总结：{'✅ 全部通过' if ok else '❌ 有未通过项'}")

        csv_path = os.path.join(out_dir, "land.csv")
        with open(csv_path, "w", encoding="utf-8", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "t_cmd", "cmd_n", "cmd_e", "cmd_d",
                        "act_n", "act_e", "act_d", "cmd_vn", "cmd_ve", "cmd_vd"])
            for r in log:
                w.writerow([f"{r['t']:.4f}", f"{r['t_cmd']:.4f}",
                            *[f"{x:.6f}" for x in r["cmd"]],
                            *[f"{x:.6f}" for x in r["act"]],
                            *[f"{x:.6f}" for x in r["cmd_v"]]])
        out = {"ok": ok, "criteria": items, "touchdown_result": res,
               "ground_drive": {"ok": drive_ok, "dist_m": round(drive_dist, 4),
                                 "steady_mps": round(drive_v, 4),
                                 "arrive_err_m": (round(drive_err, 4)
                                                   if drive_err == drive_err else None),
                                 "duration_s": round(drive_t, 3),
                                 "heading_err_deg": round(drive_head, 2),
                                 "track": [[round(float(v.get(k, 0)), 4)
                                            for k in ("t", "n", "e", "psi",
                                                      "v", "w", "remain")]
                                           for v in drive_log]},
               "traj_duration_s": round(T, 4),
               "traj_pieces": len(traj.pieces),
               "traj_end_enu": [round(float(x), 4) for x in p_end],
               "traj_end_vel_enu": [round(float(x), 4) for x in v_end],
               "rows": len(rows)}
        with open(os.path.join(out_dir, "land.json"), "w", encoding="utf-8") as f:
            json.dump(out, f, ensure_ascii=False, indent=2)
        say(f"已写出 {csv_path} 与 land.json")
        return EXIT_OK if ok else EXIT_CRITERIA

    finally:
        if proc is not None:
            try:
                subprocess.run(["bash", os.path.join(sitl_dir, "scripts", "stop.sh")],
                               capture_output=True, text=True, timeout=60)
            except Exception:
                pass


def do_track(cfg, run_dir: str, label: str, alt: float | None,
             no_launch: bool, mask: int | None = None) -> int:
    """Stage 3b：起 PX4 SITL，把空中段指令流真正喂进 Offboard，量跟踪误差"""
    import px4_track
    from trajectory import Trajectory

    t = cfg["track"]
    alt = float(alt if alt is not None else t["takeoff_alt_m"])
    plan = os.path.join(run_dir, "capture", f"plan_{label}.yaml")
    if not os.path.exists(plan):
        raise EnvError(f"找不到 {plan}，先跑 capture")

    traj = Trajectory.from_yaml(plan)
    dims = sorted({p.dimensions for p in traj.pieces})
    if dims != [3]:
        raise EnvError(f"track 只接受纯空中轨迹（3 维），{label} 的维数是 {dims}。"
                       f"地面段应走 DriveController，不进 PX4 Offboard。")
    stream, align = _build_stream(cfg, traj)
    rows = stream["rows"]
    say(f"指令流 {len(rows)} 帧 @ {cfg['bridge']['ctrl_hz']} Hz，"
        f"总时长 {stream['meta']['t_total_s']:.2f}s，对齐 {align}")

    out_dir = os.path.join(run_dir, "track")
    os.makedirs(out_dir, exist_ok=True)

    sitl_dir = os.path.normpath(os.path.join(HERE, t["sitl_cwd"]))
    sitl_log = os.path.join(out_dir, "sitl.log")
    proc = None
    tracker = None
    try:
        if not no_launch:
            say("清理可能残留的 PX4 / Gazebo")
            subprocess.run(["bash", os.path.join(sitl_dir, "scripts", "stop.sh")],
                           capture_output=True, text=True)
            # SITL 的 parameters*.bson 会记上一次运行的状态，不删会导致起飞失败
            for pat in ("parameters*.bson", "parameters*.bson.bak"):
                for f in glob.glob(os.path.join(os.path.dirname(
                        os.path.dirname(os.path.dirname(plan))), "**", pat), recursive=True):
                    try:
                        os.remove(f)
                    except OSError:
                        pass
            say(f"启动 SITL（{sitl_dir}/scripts/run_sitl.sh）")
            with open(sitl_log, "w", encoding="utf-8") as lf:
                proc = subprocess.Popen(
                    ["bash", os.path.join(sitl_dir, "scripts", "run_sitl.sh")],
                    cwd=sitl_dir, stdout=lf, stderr=subprocess.STDOUT,
                    start_new_session=True)
        else:
            say("--no-launch：复用已在跑的 SITL")

        tracker = px4_track.Px4Tracker(port=t["port"], local=t["local"],
                                      type_mask=int(mask if mask is not None
                                                    else t.get("type_mask", 3008)))
        if not tracker.wait_ready(timeout=float(t["wait_ready_s"])):
            raise EnvError(f"{t['wait_ready_s']} s 内没等到 SITL 就绪")
        tracker.stream_interval()
        say("SITL 已就绪")

        tracker.takeoff(alt)
        tracker.switch_offboard()
        hov = tracker.hover_check(float(t["pre_hover_s"]), float(t["pre_hover_tol_m"]))
        if not hov["ok"]:
            # 连零速度悬停都保不住 → 问题在推力/构型/模式，跟轨迹跟踪无关。
            # 这时候跑下去只会得到一堆无意义的“跟踪误差”，不如直接报清楚。
            raise EnvError(
                f"PX4 在 Offboard 下无法保高（漂移 {hov['drift_m']} m > "
                f"{hov['tol_m']} m）。先排查：\n"
                f"  · 飞行构型/摆臂角度是否与 CA_ROTOR 模型一致\n"
                f"  · 推力上限是否够（悬停是否已饱和）\n"
                f"  · EKF 高度估计是否正常")
        say(f"开始 {t['rate_hz']:.0f} Hz 跟踪（中止阈值 {t['err_abort_m']} m 持续 "
            f"{t['abort_persist_s']} s）")
        log = tracker.track(
            rows, rate_hz=float(t["rate_hz"]),
            err_abort_m=float(t["err_abort_m"]),
            abort_persist_s=float(t["abort_persist_s"]),
            max_duration_s=(float(t["max_duration_s"]) or None))

        metrics = px4_track.tracking_metrics(log)
        metrics["aborted"] = tracker.aborted
        metrics["label"] = label
        metrics["takeoff_alt_m"] = alt
        metrics["pre_hover"] = tracker.pre_hover
        metrics["yaw_offset_deg"] = round(math.degrees(tracker.yaw_offset), 3)
        metrics["trajectory"] = {"plan_id": traj.plan_id, "dimensions": dims,
                                 "n_pieces": len(traj.pieces),
                                 "duration_s": round(traj.total_duration, 4)}

        # 判据
        crit = []
        crit.append((metrics["err_h_rms_m"] <= t["pass_err_h_rms_m"],
                     "水平误差 RMS", f"{metrics['err_h_rms_m']:.3f} m ≤ "
                     f"{t['pass_err_h_rms_m']} m"))
        crit.append((metrics["err_h_max_m"] <= t["pass_err_h_max_m"],
                     "水平误差 峰值", f"{metrics['err_h_max_m']:.3f} m ≤ "
                     f"{t['pass_err_h_max_m']} m"))
        crit.append((metrics["err_v_rms_m"] <= t["pass_err_v_rms_m"],
                     "垂直误差 RMS", f"{metrics['err_v_rms_m']:.3f} m ≤ "
                     f"{t['pass_err_v_rms_m']} m"))
        crit.append((tracker.aborted is None, "未触发中止",
                     tracker.aborted or "全程未超差"))
        metrics["criteria"] = [{"ok": ok, "name": n, "detail": d} for ok, n, d in crit]
        metrics["ok"] = all(ok for ok, _, _ in crit)

        print("\n" + "=" * 78)
        print(f"PX4 Offboard 跟踪验收 [{label}]")
        print("=" * 78)
        for ok, n, d in crit:
            print(f"  {'✅' if ok else '❌'} {n:<16}{d}")
        print("-" * 78)
        print(f"  {'✅ 全部通过' if metrics['ok'] else '❌ 有未通过项'}")
        print(f"  3D RMS {metrics['err_3d_rms_m']} m，末端水平误差 "
              f"{metrics['final_err_h_m']} m，估计纯滞后 {metrics['best_lag_s']} s "
              f"（该滞后下水平误差 {metrics['err_h_at_best_lag_m']} m）")

        with open(os.path.join(out_dir, f"track_{label}.json"), "w", encoding="utf-8") as f:
            json.dump(metrics, f, ensure_ascii=False, indent=2)
        # 原始逐帧日志（CSV，便于画图/复核）
        if log:
            with open(os.path.join(out_dir, f"track_{label}.csv"), "w", encoding="utf-8") as f:
                f.write("t,t_cmd,cmd_n,cmd_e,cmd_d,act_n,act_e,act_d,"
                        "cmd_vn,cmd_ve,cmd_vd,act_vn,act_ve\n")
                for r in log:
                    c, a, cv, av = r["cmd"], r["act"], r["cmd_v"], r["act_v"]
                    f.write(f"{r['t']:.4f},{r['t_cmd']:.4f},"
                            f"{c[0]:.5f},{c[1]:.5f},{c[2]:.5f},"
                            f"{a[0]:.5f},{a[1]:.5f},{a[2]:.5f},"
                            f"{cv[0]:.5f},{cv[1]:.5f},{cv[2]:.5f},"
                            f"{av[0]:.5f},{av[1]:.5f}\n")
        say(f"已写出 {out_dir}/track_{label}.json 与 .csv")
        return EXIT_OK if metrics["ok"] else EXIT_CRITERIA
    finally:
        if tracker is not None:
            try:
                tracker.land()
            except Exception as e:              # noqa: BLE001
                warn(f"降落收尾异常（已忽略）：{e}")
        if proc is not None or not no_launch:
            try:
                subprocess.run(["bash", os.path.join(sitl_dir, "scripts", "stop.sh")],
                               capture_output=True, text=True, timeout=60)
                say("SITL 已停止")
            except Exception as e:              # noqa: BLE001
                warn(f"停止 SITL 异常：{e}")


# ============================================================ CLI
def main(argv=None) -> int:
    cfg = load_config()
    ap = argparse.ArgumentParser(
        description="007-srp-bridge 唯一入口",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="退出码：0 全部通过 / 1 判据未达成 / 2 环境错误")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p_cap = sub.add_parser("capture", help="采集轨迹")
    p_cap.add_argument("--no-launch", action="store_true",
                       help="复用已在跑的仿真，不自己起")

    p_chk = sub.add_parser("check", help="离线验收")
    p_chk.add_argument("--run", default=None, help="指定 results 子目录（默认 latest）")

    p_plot = sub.add_parser("plot", help="出图")
    p_plot.add_argument("--run", default=None)

    p_all = sub.add_parser("all", help="采集 + 验收 + 出图")
    p_all.add_argument("--no-launch", action="store_true")

    p_br = sub.add_parser("bridge", help="Stage 3：轨迹 → PX4 指令流（离线）")
    p_br.add_argument("--run", default=None)
    p_br.add_argument("--only", default=None, choices=["ground", "air"],
                      help="只处理某一类轨迹")

    p_tr = sub.add_parser("track", help="Stage 3b：起 PX4 SITL 实际跟踪空中段")
    p_tr.add_argument("--run", default=None)
    p_tr.add_argument("--label", default="air", choices=["air", "ground"])
    p_tr.add_argument("--alt", type=float, default=None,
                      help="起飞悬停高度 m（默认取 config.track.takeoff_alt_m）")
    p_tr.add_argument("--no-launch", action="store_true",
                      help="复用已在跑的 SITL")
    p_tr.add_argument("--mask", type=int, default=None,
                      help="覆盖 type_mask（2048=含加速度前馈/推荐；3008=不含前馈；2560=非法组合会掉高）")

    p_td = sub.add_parser("touchdown", help="Stage 4：生成带速触地末段（离线验收）")
    p_td.add_argument("--run", default=None)
    p_td.add_argument("--landing", nargs=2, type=float, default=None,
                      metavar=("X", "Y"),
                      help="指定落点（ENU）；不给则沿末段航向自动延伸")

    p_ld = sub.add_parser("land", help="Stage 4b：起 PX4 实际执行「空中段→带速触地→接管」")
    p_ld.add_argument("--run", default=None)
    p_ld.add_argument("--alt", type=float, default=None,
                      help="起飞悬停高度 m（默认取 config.track.takeoff_alt_m）")
    p_ld.add_argument("--no-launch", action="store_true",
                      help="复用已在跑的 SITL")
    p_ld.add_argument("--skip-air", action="store_true",
                      help="跳过空中段，直接从当前悬停处下潜（快调试用）")

    sub.add_parser("selftest", help="检查器自检（不需要仿真）")

    args = ap.parse_args(argv)

    try:
        if args.cmd == "selftest":
            return do_selftest(cfg)

        if args.cmd == "capture":
            if not container_running(cfg):
                raise EnvError(f"容器 {cfg['container']['name']} 没在运行。\n"
                               f"  启动：docker run -d --name {cfg['container']['name']} "
                               f"--gpus all -v ~/srp_work:/work -w /work "
                               f"srp-jazzy:deps sleep infinity")
            if not dex_bare(cfg, f"test -f {cfg['container']['install_setup']} "
                                 f"&& echo yes || echo no").strip() == "yes":
                raise EnvError(f"{cfg['container']['install_setup']} 不存在——还没编译。\n"
                               f"  先跑 scripts/simulation_build.sh 和 navigation_build.sh")
            ts, run_dir = new_run_dir()
            say(f"结果目录 results/{ts}")
            cap_info = capture(cfg, args.no_launch, run_dir, ts)
            moved = copy_capture_from_container(cfg, ts, run_dir)
            if moved:
                say(f"拷回 {len(moved)} 个文件到 capture/")

            manifest = {
                "experiment": "007-srp-bridge",
                "timestamp": ts,
                "config_snapshot": cfg,
                "no_launch": bool(args.no_launch),
                "capture": cap_info,
                "files": moved,
            }
            with open(os.path.join(run_dir, "manifest.json"), "w", encoding="utf-8") as f:
                json.dump(manifest, f, ensure_ascii=False, indent=2)
            update_latest(run_dir)

            bad = [g["label"] for g in cap_info["goals"] if not g.get("ok")]
            if bad:
                fail(f"以下目标没采到有效轨迹：{bad}")
                return EXIT_CRITERIA
            say("采集完成")
            return EXIT_OK

        if args.cmd == "check":
            rc, _ = do_check(cfg, resolve_run_dir(args.run))
            return rc

        if args.cmd == "plot":
            return do_plot(cfg, resolve_run_dir(args.run))

        if args.cmd == "bridge":
            return do_bridge(cfg, resolve_run_dir(args.run), args.only)

        if args.cmd == "track":
            return do_track(cfg, resolve_run_dir(args.run), args.label,
                            args.alt, args.no_launch, args.mask)

        if args.cmd == "touchdown":
            return do_touchdown(cfg, resolve_run_dir(args.run), args.landing)
        if args.cmd == "land":
            return do_land(cfg, resolve_run_dir(args.run), args.alt,
                           args.no_launch, args.skip_air)

        if args.cmd == "all":
            ts, run_dir = new_run_dir()
            say(f"结果目录 results/{ts}")
            cap_info = capture(cfg, args.no_launch, run_dir, ts)
            moved = copy_capture_from_container(cfg, ts, run_dir)
            with open(os.path.join(run_dir, "manifest.json"), "w", encoding="utf-8") as f:
                json.dump({"experiment": "007-srp-bridge", "timestamp": ts,
                           "config_snapshot": cfg, "no_launch": bool(args.no_launch),
                           "capture": cap_info, "files": moved},
                          f, ensure_ascii=False, indent=2)
            update_latest(run_dir)

            bad = [g["label"] for g in cap_info["goals"] if not g.get("ok")]
            if bad:
                fail(f"采集失败：{bad}")
                return EXIT_CRITERIA
            rc, _ = do_check(cfg, run_dir)
            do_plot(cfg, run_dir)
            return rc

        return EXIT_ENV
    except EnvError as e:
        fail(str(e))
        return EXIT_ENV
    except KeyboardInterrupt:
        warn("被中断")
        return EXIT_ENV


if __name__ == "__main__":
    sys.exit(main())
