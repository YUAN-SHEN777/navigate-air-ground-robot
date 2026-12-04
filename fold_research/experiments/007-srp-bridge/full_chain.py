#!/usr/bin/env python3
"""full_chain.py —— 地面 → 起飞 → 带速降落的完整链路（可视化用）

这就是 008 里一直没做的「混合轨迹执行」。四段串起来：

    ① 地面段    GROUND_DRIVE + 摆臂 34°，跟 `plan_ground.yaml`（2D MINCO）
    ② 构型过渡  POSCTL → 档位回空中 45° → 摆臂回 0°（桨朝上）
    ③ 起飞      AUTO.TAKEOFF 到 plan_land 起点上方 0.3 m
    ④ 带速降落  Offboard：折摆臂 34° → 跟 `plan_land.yaml`
                （终端速度 (0.36, 0, −0.08) 来自 MINCO 边界条件，
                 触地前 1.0 s 切地面档（= mux mode_travel_s））→ 触地后 AUTO.EXTERNAL1 → 短距离直行

⚠️ 过渡段的顺序不能换（每一步都对应一个已实测的约束）
------------------------------------------------------
1. **必须先离开 GROUND_DRIVE，再切档位**
   `ground_drive` 激活时会发 `setpoint_config{TYPE_DIRECT_ACTUATORS}` 直写
   `actuator_motors`，而 `AirGroundMux` 是按**档位角**决定这四路给轮还是给桨的。
   若在 GROUND_DRIVE 里就把档位切到 45°，模块输出的差速轮指令会直接打到
   螺旋桨上。
2. **离开 GROUND_DRIVE 要切一个不产生推力的模式**
   用 POSCTL（地面、油门杆中位 → 怠速）。直接切 AUTO.TAKEOFF 会在档位还停在
   135°（地面档）的那 1 s 内把起飞推力送到轮子上，车会窜出去。
3. **档位先回空中，摆臂再回 0°**
   档位有 `<mode_travel_s>1.0</mode_travel_s>` 行程模型；摆臂 34°→0° 按
   `GD_SERVO_RATE=40 °/s` 约 0.85 s。都到位后再起飞，桨才朝正上方。

⚠️ 全链路必须共用一个 MavBackend：PX4 是 UDP 服务器，只向最后一个源端口发遥测。

用法
----
  ./scripts/start_gui.sh                                   # 先起带界面的仿真
  python3 full_chain.py --run results/<ts> --no-launch     # 再跑全链路
"""

from __future__ import annotations

import argparse
import math
import os
import re
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "002-ground-drive"))

import arm_steer_ab as AB                                   # noqa: E402
import ground_follow as GF                                  # noqa: E402
import px4_track                                            # noqa: E402
import run as RUN                                           # noqa: E402
from drive_controller import McBackend, MavBackend, GD_MAX_SPEED   # noqa: E402
import drive_controller as GZ                                      # noqa: E402
from px4_track import (M_MAIN_AUTO, M_MAIN_POSCTL,          # noqa: E402
                       M_SUB_TAKEOFF, ensure_mode)
from trajectory import Trajectory                           # noqa: E402


def say(m: str) -> None:
    print(m, flush=True)


def pivot_to(mav: MavBackend, psi_target: float, timeout: float = 12.0) -> bool:
    """在 GROUND_DRIVE 里原地转到 psi_target（NED）。满舵 pivot ≈ 30 °/s。"""
    from drive_controller import wrap_pi
    # 前提：GD_TURN_SLOW=1.0（满舵时纵向归零）且 mc_fwd=0 → 纯原地搓转
    mav.mc_fwd = 0.0
    mav.mc_aux2 = 1.0
    t0 = time.time()
    while time.time() - t0 < timeout:
        mav.poll()
        err = wrap_pi(psi_target - float(mav.psi))
        if abs(err) < math.radians(6.0):
            mav.mc_steer = 0.0
            mav.pump(0.4)
            say(f"  航向对准完成：{math.degrees(float(mav.psi)):+.1f}°"
                f"（用时 {time.time() - t0:.1f} s）")
            return True
        mav.mc_steer = math.copysign(1.0, err)
        time.sleep(0.05)
    mav.mc_steer = 0.0
    mav.pump(0.4)
    say(f"  ⚠️ 航向对准超时（{math.degrees(float(mav.psi)):+.1f}°）")
    return False


PROP_TOPIC = "/airground_0/command/prop_speed"


def read_prop_omega(timeout: float = 6.0):
    """读 Gazebo 侧螺旋桨指令（`gz.msgs.Actuators.velocity`，单位 rad/s）。

    这是判断「mux 现在是空中档还是地面档」最直接的探针：
    `AirGroundMux` 在地面档会把螺旋桨强制写 0，空中档才把推力换算成转速。
    返回 None 表示读不到（gz 没起 / 分区不对）。
    """
    env = dict(os.environ, GZ_PARTITION=os.environ.get("GZ_PARTITION", "fold"))
    try:
        r = subprocess.run(["gz", "topic", "-e", "-t", PROP_TOPIC, "-n", "1"],
                           capture_output=True, text=True, env=env,
                           timeout=timeout)
    except Exception:
        return None
    vals = [float(x) for x in re.findall(r"velocity:\s*([-\d.eE+]+)", r.stdout)]
    return vals or None


def wait_gear_engaged(max_s: float = 2.5):
    """等档位啮合到地面档（判据：mux 已把螺旋桨归零）。

    ⚠️ 必须等：mux 的 `<mode_travel_s>=1.0`，而轨迹侧切档时刻有抖动。
       不等就可能「桨还在转」就开始驱动轮子 —— 实测桨会收到 ≈35% 油门
       （354 rad/s），把 34° 构型的车往后推，看起来就是「轮子不转、车倒退」。
    """
    t0 = time.time()
    while time.time() - t0 < max_s:
        w = read_prop_omega()
        if w is not None and max(abs(x) for x in w) < 1e-6:
            return True, time.time() - t0
        time.sleep(0.1)
    return False, time.time() - t0


def transition_to_flight(mav: MavBackend) -> bool:
    """GROUND_DRIVE → POSCTL → 档位空中 → 摆臂 0°（顺序不可换，见文件头）"""
    say("\n══ ② 构型过渡：地面 → 空中 ══")
    # ⚠️ **不能**把 mc_fwd 设成 None：POSCTL 带 `mode_req_manual_control`，
    #    一旦停止发 MANUAL_CONTROL，0.5 s 后 `manual_control_signal_lost`
    #    → `manual_control_setpoint.valid=false` → 切 POSCTL 被拒
    #    （2026-12-05 实测：连试 6 次全部 rejected，一直停在 0x0b040000）。
    #    改成持续发「零杆量」：模块输出为 0（轮子停），但手动控制通路保持有效。
    mav.mc_fwd = 0.0
    mav.mc_steer = 0.0
    mav.mc_aux2 = 0.0
    mav.pump(0.8)

    if not ensure_mode(mav, M_MAIN_POSCTL, 0, "POSCTL（先离开 GROUND_DRIVE）"):
        return False
    say("  已离开 GROUND_DRIVE（control_allocator 恢复，地面档下推力≈0）")
    mav.pump(1.2)

    mav.cmd(187, -1.0, 0, 0, 0, 0, 0, 2)      # 档位 → 45° 空中
    say("  档位 → 45° 空中（等 mux 行程 1 s）")
    mav.pump(2.2)

    mav.cmd(187, -1.0, 0, 0, 0, 0, 0, 1)      # 摆臂 → 0° 桨位
    say("  摆臂 → 0°（等舵机 0.85 s）")
    mav.pump(2.2)
    say(f"  过渡完成，alt={-mav.d:.2f} m，mode=0x{(mav.custom_mode or 0):08x}")
    return True


def check_landing_clear(traj, robot_radius: float = 0.28,
                        margin: float = 0.10) -> tuple[bool, str]:
    """检查降落轨迹的**下降段**会不会碰到障碍。

    为什么必须有这道检查：`track()` 是把轨迹平移到接管点执行的。一旦接管点
    不是规划的起点，整条降落轨迹就被平移了 —— 2026-12-05 实测落点落进
    `flight_barrier`（x∈[2.4,2.8]、高 0.7 m），最后一段擦着墙下去。
    宁可提前报错也不要撞。

    判据：沿轨迹采样，若某点的水平位置落在某个障碍的**膨胀矩形**
    （障碍盒 + 机器人半径 + 余量）内，且该点高度低于障碍顶面 + 余量，则碰撞。
    返回 (是否安全, 原因)。
    """
    try:
        from plot_all import load_world_obstacles
        obs, src = load_world_obstacles()
    except Exception as e:                      # noqa: BLE001
        return True, f"无法读取世界障碍（{e}），跳过检查"
    if not obs:
        return True, "世界内无障碍，跳过检查"

    T = float(traj.total_duration)
    for s in np.arange(0.0, T + 1e-9, 0.02):
        p = np.asarray(traj.position(s), float)
        z = float(p[2])
        for ob in obs:
            if z > ob["z1"] + margin:
                continue                       # 高于障碍顶面，过飞安全
            if (ob["x0"] - robot_radius - margin <= p[0] <= ob["x1"] + robot_radius + margin
                    and ob["y0"] - robot_radius - margin <= p[1] <= ob["y1"] + robot_radius + margin):
                return False, (f"t={s:.2f}s 位置 ({p[0]:+.2f},{p[1]:+.2f},{z:.2f}) "
                               f"撞上「{ob['name']}」"
                               f"(x∈[{ob['x0']:+.2f},{ob['x1']:+.2f}], "
                               f"y∈[{ob['y0']:+.2f},{ob['y1']:+.2f}], "
                               f"z∈[{ob['z0']:.2f},{ob['z1']:.2f}])")
    return True, f"降落走廊无碰撞（{len(obs)} 条障碍已检查，来源 {os.path.basename(src or '')}）"


def main() -> int:
    ap = argparse.ArgumentParser(description="地面→起飞→带速降落 全链路")
    ap.add_argument("--run", default=None, help="results/<ts>（默认取最新）")
    ap.add_argument("--no-launch", action="store_true",
                    help="复用已在跑的仿真（配合 scripts/start_gui.sh）")
    ap.add_argument("--port", type=int, default=18570)
    ap.add_argument("--local", type=int, default=14624)
    ap.add_argument("--plan-ground", default=None)
    ap.add_argument("--plan-land", default=None)
    ap.add_argument("--skip-ground", action="store_true", help="跳过地面段")
    ap.add_argument("--world", default="airground",
                    help="PX4 执行世界的名字。默认 airground（只有地面，是历来验证用的）；"
                         "用 airground_obstacles 会带上 SRP 规划世界的 4 条障碍。\n"
                         "⚠️ 用障碍世界时会暴露一个已知问题：本脚本把 plan_land "
                         "平移到机器人当前位置，落点可能落在 flight_barrier 里"
                         "（实测 t=4.02 s 水平误差 0.368 m，擦着 0.7 m 的墙落下）。"
                         "正确做法是按任务序列用**绝对坐标**依次执行 ground→air→land，"
                         "那是 008 混合轨迹执行要做的事。")
    ap.add_argument("--ground-speed", type=float, default=2.0,
                    help="地面段速度剖面缩放（SRP 规划的是 ground_speed=0.6 m/s，"
                         "2.0 → 直线巡航 ~1.2 m/s）。⚠️ 2026-12-05：原默认 1.0，"
                         "但跟踪器里还有一个写死的 0.45 封顶，实际只跑 0.43。"
                         "两个封顶都已去掉，现由 v_allow(roll)=V_MAX×(1−|roll|) 限")
    ap.add_argument("--drive-after", type=float, default=8.0,
                    help="触地后再直线行驶多少秒（0=不走）。世界已扩到 "
                         "x∈[-6,12]，落点 x=6.0 后还有 6 m 余量")
    ap.add_argument("--handover-speed", type=float, default=0.36,
                    help="触地交接速度 m/s，应与 MINCO 终端水平速度一致，避免落地减速")
    ap.add_argument("--fold-alt", type=float, default=None,
                    help="空中折展门限高度 m（默认取 config.touchdown.fold_alt_m）。"
                         "⚠️ 不是越低越好：折展要 0.7 s、切档行程 1.0 s，"
                         "两者相加 × 下降率 就是最小可行高度（≈0.65 m）")
    ap.add_argument("--fold-ramp", type=float, default=None,
                    help="折展梯形时长 s（默认取 config.touchdown.fold_ramp_s）")
    ap.add_argument("--align-yaw", action="store_true", default=True,
                    help="起飞前先在地面把车头转到降落计划的首帧航向")
    ap.add_argument("--no-align-yaw", dest="align_yaw", action="store_false")
    ap.add_argument("--goto-start", action="store_true", default=True,
                    help="降落前先飞到 plan_land 的绝对起点（默认开）")
    ap.add_argument("--no-goto-start", dest="goto_start", action="store_false",
                    help="不平移校正，直接在当前位置跟 —— 会撞障碍，仅调试用")
    ap.add_argument("--force", action="store_true",
                    help="即使降落走廊检查失败也继续（危险）")
    args = ap.parse_args()

    # ---- 定位两条轨迹 ----
    if args.run:
        run_dir = args.run
    else:
        base = os.path.join(HERE, "results")
        runs = [d for d in os.listdir(base)
                if os.path.exists(os.path.join(base, d, "capture", "plan_land.yaml"))]
        run_dir = os.path.join("results", sorted(runs)[-1])
        say(f"默认选用 {run_dir}")
    plan_g = args.plan_ground or os.path.join(HERE, run_dir, "capture",
                                              "plan_ground.yaml")
    plan_l = args.plan_land or os.path.join(HERE, run_dir, "capture",
                                            "plan_land.yaml")
    land = Trajectory.from_yaml(plan_l)
    if not land.land_at_goal:
        say("✘ plan_land 的 land_at_goal=false")
        return 2
    p_start = np.asarray(land.position(0.0), float)
    p_goal = np.asarray(land.position(float(land.total_duration)), float)
    say(f"带速触地轨迹 {land.total_duration:.3f} s / {len(land.pieces)} 段；"
        f"起点 ENU={np.round(p_start, 3)}  落点 ENU={np.round(p_goal, 3)}")

    # 提前构建指令流（两个用途）：
    #   ① `rows[0]["yaw_ned"]` = 降落计划首帧航向 → 地面段结束后先原地转到它，
    #      否则 track() 的 yaw_offset 会把整条降落轨迹的航向平移掉；
    #   ② 后面 track() 直接复用。
    cfg = RUN.load_config()
    stream, align = RUN._build_stream(cfg, land)
    rows = stream["rows"]
    psi0 = float(rows[0]["yaw_ned"])
    say(f"指令流 {len(rows)} 帧 @ {cfg['bridge']['ctrl_hz']:.0f} Hz；"
        f"降落首帧航向 {math.degrees(psi0):+.1f}°")

    # ---- 降落走廊安全检查（先判再跑）----
    safe, why = check_landing_clear(land)
    say(f"降落走廊检查：{'✅' if safe else '❌'} {why}")
    if not safe:
        say("✘ 降落轨迹会撞障碍，拒绝执行。"
            "\n  · 若用的是 --world airground（无障碍）这是误报可以忽略；"
            "\n  · 若是障碍世界，说明接管点离规划起点太远 → 整段被平移了。")
        if not args.force:
            return 5

    proc = lf = None
    if not args.no_launch:
        proc, lf = AB.start_sitl("/tmp/sitl_full_chain.log", world=args.world)

    mav = None
    try:
        mav = MavBackend(port=args.port, local=args.local)
        say(f"等待 SITL 就绪（@{args.port}）…")
        if not mav.wait_ready(timeout=90.0):
            raise RuntimeError("SITL 90 s 内未就绪")
        say("✔ SITL 就绪")

        # ══════════════ ① 地面段 ══════════════
        if not args.skip_ground:
            say("\n══ ① 地面段：GROUND_DRIVE + 摆臂 34°，跟 2D MINCO ══")
            gargs = argparse.Namespace(**vars(args))
            gargs.speed = args.ground_speed
            gargs.ld, gargs.k_psi, gargs.ff = 0.18, 2.0, 0.0
            gargs.arrive_s, gargs.arrive_m = 0.10, 0.10
            g = GF.run_follow(plan_g, gargs, mav=mav)
            say(f"  地面段：终点误差 {g['arrive_err_m']:.3f} m，"
                f"横向 RMS {g['lat_rms_m']:.3f} m，{g['duration_s']:.1f} s，"
                f"{'✅ 5/5' if g['all_ok'] else '⚠️ 有未通过项'}")
            for _k, _v in g["criteria"].items():
                if not _v["ok"]:
                    say(f"    ❌ {_k}: {_v['detail']}")

        # ══════════════ ② 构型过渡 ══════════════
        # 起飞前先在地面把车头转到降落计划的起始航向。
        # 否则 `track()` 的 yaw_offset 会把整条降落轨迹的航向平移掉
        # （2026-12-05 实测：地面段停在 −168.6°，offset 达 +101.3° →
        #  降落全程侧滑 101°，位置对但姿态很丑）。
        if not args.skip_ground and args.align_yaw:
            say(f"\n  起飞前航向对准 {math.degrees(psi0):+.1f}°（降落计划首帧）")
            pivot_to(mav, psi0)

        if not transition_to_flight(mav):
            say("✘ 构型过渡失败")
            return 3

        # ══════════════ ③ 起飞 ══════════════
        say("\n══ ③ 起飞 ══")
        # ⚠️ type_mask 必须从 config 取（2048 = pos+vel+acc+yaw）。
        #    Px4Tracker 的默认值是 3008（无加速度前馈的诊断掩码），
        #    不显式传会变成“悬停自检/跟踪都用另一个配置”，与所有
        #    已验证的数字不可比（2026-12-05 实测打印出 mask=3008）。
        tracker = px4_track.Px4Tracker(
            port=args.port, local=args.local, mav=mav,
            type_mask=int(cfg["track"].get("type_mask", 2048)))
        tracker.stream_interval()
        if not ensure_mode(mav, M_MAIN_AUTO, M_SUB_TAKEOFF, "AUTO.TAKEOFF"):
            say("✘ 无法进入 AUTO.TAKEOFF")
            return 4
        take_alt = float(p_start[2]) + 0.3
        t0 = time.time()
        while time.time() - t0 < 30.0:
            mav.poll()
            if tracker.altitude() > 0.85 * take_alt:
                break
            time.sleep(0.05)
        alt_takeoff = tracker.altitude()
        say(f"  到达 {alt_takeoff:.2f} m")
        tracker.switch_offboard()

        # ══════════════ ④ 带速降落 ══════════════
        say("\n══ ④ 飞向规划起点 → 带速降落（**下降中**折展）══")
        tdc = dict(cfg.get("touchdown") or {})
        fold_alt = (args.fold_alt if args.fold_alt is not None
                    else float(tdc.get("fold_alt_m", 0.68)))
        fold_ramp = (args.fold_ramp if args.fold_ramp is not None
                     else float(tdc.get("fold_ramp_s", 0.7)))

        # ★ 摆臂**不再在最高点悬停时折**（那样会在 34° 倾斜推力下白烧 17%）。
        #   现在保持 0°（桨朝上 = 推力 100%）飞到位，只在**下降到 fold_alt
        #   以下**时才在空中折展 —— 见 `track(fold_deg=...)`，它是在轨迹
        #   循环里**非阻塞**地插 187，不会把轨迹时钟停住。
        #   悬停自检仍保留（现在是在 0° 无扰构型下检，意义更纯）。
        hov = tracker.hover_check(float(cfg["track"]["pre_hover_s"]),
                                  float(cfg["track"]["pre_hover_tol_m"]))
        if not hov["ok"]:
            say(f"⚠️ 悬停自检失败（漂移 {hov['drift_m']:.3f} m），继续")

        # ★ 把飞机送到 plan_land 的**绝对起点**，再跟轨迹。
        #   `track()` 会把轨迹平移到接管点；只有接管点 = 规划起点时，
        #   整段才会落在原本规划的位置（即避开障碍的那个落点）。
        #   2026-12-05 实测：省略这一步时，落点落进了 flight_barrier。
        if args.goto_start:
            tracker.goto_abs(float(p_start[1]), float(p_start[0]),
                             alt=float(p_start[2]),
                             yaw=float(mav.psi))
        else:
            say("  ⚠️ --no-goto-start：将在当前位置平移执行，可能撞障碍")

        stream, align = RUN._build_stream(cfg, land)
        rows = stream["rows"]
        say(f"  指令流 {len(rows)} 帧 @ {cfg['bridge']['ctrl_hz']:.0f} Hz")

        # ⚠️ **触地前就要把摇杆打到位**，否则一触地就会被“锁轮”刹停。
        #    ground_drive::driveWheels() 只读 manual_control_setpoint；
        #    005 已实测：接地瞬间没有摇杆输入会把 0.5 m/s 直接刹掉 25%。
        #    2026-12-05 实测：原版在触地后才泵 0.8 s 再给指令，视觉上就是
        #    “带着 0.36 m/s 飞下来，落地突然停住，然后重新起步”。
        #    Offboard 下 MANUAL_CONTROL 会被忽略，所以提前发是无害的；
        #    触地切到 AUTO.EXTERNAL1 的那一刻，指令已经在等着了。
        hs = float(args.handover_speed)
        mav.mc_fwd = hs / GD_MAX_SPEED
        mav.mc_steer = 0.0
        say(f"  预置触地后前进速度 {hs:.2f} m/s（mc_fwd="
            f"{mav.mc_fwd:.3f}），使触地→轮驱无减速")

        tracker.track(
            rows, rate_hz=float(cfg["track"]["rate_hz"]),
            err_abort_m=float(cfg["track"]["err_abort_m"]),
            abort_persist_s=float(cfg["track"]["abort_persist_s"]),
            max_duration_s=None,
            alt_mode="absolute",
            alt_origin=float(align.origin_enu[2]),
            switch_lead_s=float(tdc.get("switch_lead_s", 0.25)),
            gear_travel_s=float(tdc.get("gear_travel_s", 1.0)),
            land_vz_max_mps=float(tdc.get("land_vz_max_mps", 0.10)),
            land_guard_h_m=float(tdc.get("land_guard_h_m", 0.30)),
            fold_deg=float(tdc.get("fold_deg", 34.0)),
            fold_alt_m=fold_alt,
            fold_ramp_s=fold_ramp,
            fold_acc_s=float(tdc.get("fold_acc_s", 0.25)),
            ground_alt=float(tdc.get("px4_ground_alt_m", 0.073)),
            hold_s=float(tdc.get("hold_s", 10.0)))
        res = getattr(tracker, "touchdown_result", {}) or {}
        td = res.get("touchdown") or {}
        say(f"  触地：水平 {td.get('h', float('nan')):.3f} m/s，"
            f"法向指令 {td.get('vz', float('nan')):.3f} / "
            f"实测 {td.get('vz_act', float('nan')):.3f} m/s"
            f"（EKF d={td.get('ekf_d', float('nan')):.3f}）")

        # ---- 触地后继续直线行驶（验证交接 + 演示）----
        drive_dist = float("nan")
        drive_speed = float("nan")
        if args.drive_after > 0:
            say(f"\n  触地后继续直行 {args.drive_after:.1f} s @ {hs:.2f} m/s")
            # ⚠️ 必须等档位真正啮合到地面档再驱动轮子。
            #    `AirGroundMux` 按档位角把 PX4 的 control[0..3] 路由到
            #    「螺旋桨」或「轮子」：档位还是 45°（空中档）时，模块输出的
            #    轮速指令会被当成推力喂给桨。2026-12-05 实测：`switch_lead_s`
            #    只有 0.25 s（而 mux 的 mode_travel_s=1.0），触地时只走了 25%
            #    → 桨收到 354 rad/s（≈35% 油门）、轮子一动不动、车被往后推。
            #    这正是用户看到的「轮子没转、螺旋桨转、车倒退」。
            ok, waited = wait_gear_engaged()
            say(f"  档位啮合：{'✓' if ok else '⚠️ 超时'}（等 {waited:.2f} s，"
                f"桨指令 {read_prop_omega()}）")
            mc = McBackend(mav)
            n0d, e0d, psi0d = mav.pose()
            # ★ 同时取 Gazebo 真值。EKF 虽然已修好（gyro 噪声 0.025 → at_rest 恒 False），
            #   但那是“不再冻结/跳变”，不代表位置尺度没偏 —— 两个都打出来才能定案。
            pt0 = GZ.gz_pose_enu(args.world)
            t0 = time.time()
            while time.time() - t0 < args.drive_after:
                # ⚠️ 必须每拍调 poll()：`McBackend.send()` 只是设置
                #    mc_fwd / mc_steer 两个字段，真正把 MANUAL_CONTROL 和心跳
                #    发出去的是 `MavBackend.poll()`。
                #    2026-12-05 实测：漏了它 → 8 s 内一条摇杆指令都没发出去，
                #    位移 0.02 m、均速 0.00 m/s（原地不动）。
                mav.poll()
                mc.send(hs, 0.0)
                time.sleep(0.05)
            mc.send(0.0, 0.0)
            mav.pump(0.6)
            n1d, e1d, _ = mav.pose()
            pt1 = GZ.gz_pose_enu(args.world)
            dn, de = float(n1d) - float(n0d), float(e1d) - float(e0d)
            drive_dist = math.hypot(dn, de)
            along = dn * math.cos(float(psi0d)) + de * math.sin(float(psi0d))
            dt = time.time() - t0
            drive_speed = along / max(dt, 1e-6)
            say(f"  直行结果：位移 {drive_dist:.2f} m，沿航向进度 {along:+.2f} m，"
                f"均速 {drive_speed:.2f} m/s（指令 {hs:.2f}），用时 {dt:.1f} s")
            if pt0 and pt1:
                # 真值：ENU 的 y 就是 NED 的 n（北），x 就是 e（东）
                tn = (pt1[1] - pt0[1])
                te = (pt1[0] - pt0[0])
                t_along = tn * math.cos(float(psi0d)) + te * math.sin(float(psi0d))
                say(f"  └ 真值对照：位移 {math.hypot(tn, te):.2f} m，"
                    f"沿航向 {t_along:+.2f} m，均速 {t_along / max(dt, 1e-6):.2f} m/s")
            else:
                say("  └ 真值对照：⚠️ 读不到 Gazebo 真值")

        say("\n══ 全链路完成 ══")
        say(f"  ① 地面段  {'（已跳过）' if args.skip_ground else ('✅ 5/5' if g['all_ok'] else '⚠️')}")
        say(f"  ①b 折展     {res.get('fold_deg', 0.0):.0f}° @ 空中 "
            f"fold_alt={fold_alt:.2f} m / ramp {fold_ramp:.2f} s"
            f"（{'✅ 完成' if res.get('fold_done') else '⚠️ 未完成'}）")
        say(f"  ② 构型过渡 ✅")
        say(f"  ③ 起飞     {alt_takeoff:.2f} m")
        say(f"  ④ 触地     水平 {td.get('h', float('nan')):.3f} / "
            f"法向指令 {td.get('vz', float('nan')):.3f} / "
            f"实测 {td.get('vz_act', float('nan')):.3f} m/s")
        say(f"  ④b 直行     {drive_dist:.2f} m / {args.drive_after:.1f} s"
            f"（均速 {drive_speed:.2f} m/s）")
        say(f"  ④c 落点     规划 ENU=({p_goal[0]:+.2f},{p_goal[1]:+.2f})")
        return 0

    finally:
        try:
            mav.mc_fwd = None
            mav.mc_steer = 0.0
            mav.mc_aux2 = 0.0
            mav.set_param("GD_TURN_SLOW", 1.0)
            mav.pump(0.4)
        except Exception:                     # noqa: BLE001
            pass
        if not args.no_launch:
            AB.stop_sitl(proc, lf)


if __name__ == "__main__":
    sys.exit(main())
