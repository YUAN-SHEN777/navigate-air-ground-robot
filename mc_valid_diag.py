#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""诊断 manual_control_setpoint.valid —— ground_drive 的硬性前提

背景：007 的 do_land 在触地后切 AUTO.EXTERNAL1，再发 mc_fwd=0.3 想驱动轮子，
实测机器人几乎不动（0.021 m），但把 sign 取反结果又一样（0.225 vs 0.239），
说明 MC 指令根本没生效，不是符号问题。

ground_drive.cpp 的两个入口都有硬性检查：
    :747   updateModeSwitch(): if (!copy || !mcs.valid) return;
    :790   driveWheels():      同左
所以要么报文没到，要么被 ManualControlSelector 判为 invalid。

本脚本逐段打印：
    ① COM_RC_IN_MODE（选择器放行条件）
    ② manual_control_input     （mavlink_receiver 收到后发布的原始输入）
    ③ manual_control_setpoint  （选择器之后，ground_drive 真正读的）

用法：python3 mc_valid_diag.py
"""
import subprocess
import sys
import threading
import time

SITL_ROOT = "/home/yuan/robot air-ground/robot_urdf (4)/fold_research"
sys.path.insert(0, f"{SITL_ROOT}/experiments/002-ground-drive")
from drive_controller import MavBackend  # noqa: E402

LOG = "/tmp/mc_valid_diag.log"
PORT = 18570
LOCAL = 14620


def pxh(proc, cmd, wait=2.0):
    """向 PX4 的 stdin shell 发命令"""
    try:
        proc.stdin.write((cmd + "\n").encode())
        proc.stdin.flush()
    except Exception as e:  # noqa: BLE001
        print(f"  写入失败：{e}")
    time.sleep(wait)


def tail(n=4000):
    try:
        with open(LOG, "r", encoding="utf-8", errors="replace") as f:
            return f.read()[-n:]
    except OSError:
        return ""


def show(title, keys):
    print(f"\n--- {title} ---")
    txt = tail(6000)
    for line in txt.splitlines():
        if any(k in line for k in keys):
            print("   " + line.strip())


def main() -> int:
    print("清理残留进程")
    subprocess.run(["bash", f"{SITL_ROOT}/scripts/stop.sh"],
                   capture_output=True, text=True)
    open(LOG, "w").close()
    lf = open(LOG, "w", encoding="utf-8")
    proc = subprocess.Popen(
        ["bash", f"{SITL_ROOT}/scripts/run_sitl.sh"],
        cwd=SITL_ROOT, stdin=subprocess.PIPE,
        stdout=lf, stderr=subprocess.STDOUT, start_new_session=True)

    feeder_stop = threading.Event()
    try:
        mav = MavBackend(port=PORT, local=LOCAL)
        if not mav.wait_ready(90.0):
            print("❌ 90 s 内 SITL 未就绪")
            return 2
        print("✅ SITL 就绪")

        # 后台持续发 mc_fwd（poll() 里才会带 MANUAL_CONTROL）
        mav.mc_fwd = 0.3

        def feeder():
            while not feeder_stop.is_set():
                mav.poll()
                time.sleep(0.02)

        th = threading.Thread(target=feeder, daemon=True)
        th.start()
        print("已开始每 20 ms 发一条 MANUAL_CONTROL(x=300, z=500)")

        # ① 选择器条件
        pxh(proc, "param show COM_RC_IN_MODE", 2.0)
        show("① COM_RC_IN_MODE", ["COM_RC_IN_MODE"])

        # ② 原始输入
        pxh(proc, "listener manual_control_input -n 3", 3.0)
        show("② manual_control_input（PX4 收到的原始报文）",
             ["manual_control_input", "pitch", "valid", "data_source"])

        # ③ 选择器之后
        pxh(proc, "listener manual_control_setpoint -n 3", 3.0)
        show("③ manual_control_setpoint（ground_drive 真正读的）",
             ["manual_control_setpoint", "pitch", "valid", "data_source"])

        # ④ 模块自己看到了什么
        pxh(proc, "ground_drive status", 2.0)
        show("④ ground_drive status", ["ground_drive", "mode", "landed",
                                        "above", "v_cmd", "sticks"])

        print("\n" + "=" * 70)
        txt = tail(12000)
        has_input = "manual_control_input" in txt
        print(f"  监听输出是否出现：{'是' if has_input else '否（PX4 shell 可能没接上）'}")
        print("  判断依据：③ 里若 valid=False 或 pitch=0，说明卡在选择器；")
        print("            ② 里若 valid=False，说明报文没被接收。")

        # 尝试补救
        pxh(proc, "param set COM_RC_IN_MODE 1", 2.0)
        pxh(proc, "listener manual_control_setpoint -n 3", 3.0)
        show("⑤ 设 COM_RC_IN_MODE=1 之后", ["manual_control_setpoint", "pitch", "valid"])
        return 0

    finally:
        feeder_stop.set()
        time.sleep(0.2)
        try:
            subprocess.run(["bash", f"{SITL_ROOT}/scripts/stop.sh"],
                           capture_output=True, text=True, timeout=60)
        except Exception:  # noqa: BLE001
            pass
        lf.close()
        print(f"\n完整日志：{LOG}")


if __name__ == "__main__":
    sys.exit(main())
