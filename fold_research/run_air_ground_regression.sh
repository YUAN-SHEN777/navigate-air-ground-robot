#!/usr/bin/env bash
#
# run_air_ground_regression.sh —— P3 空地统一任务一键回归
#
# 用法：
#   ./run_air_ground_regression.sh              # 跑 1 次
#   RUNS=3 ./run_air_ground_regression.sh       # 连跑 3 次（每次都重启 SITL）
#   TAG=my ./run_air_ground_regression.sh       # 换标签，日志/录制另存
#   AIR=3,0 GROUND=3,2 PSI=90 ./run_air_ground_regression.sh
#
# 返回码：0 = 全部通过；1 = 有失败项；2 = 仿真没起来
#
# 判据（由 air_ground_mission.py 自己算）：
#   着陆点误差 < 0.50 m  且  地面终点误差 < 0.30 m
#
# 为什么每次都要重启 SITL：
#   实测在同一次 SITL 里跑第二轮，AUTO.TAKEOFF 常被拒（落地瞬时 disarm 后
#   状态机没复位），所以连跑必须一场一次。
#
# 注意：会删除 parameters*.bson —— PX4 SITL 参数会持久化，
#       不清会让下一次运行带着上一次的参数。

set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4="${PX4_DIR:-$HOME/PX4-Autopilot}"
BOARD="${BOARD:-fold}"
TAG="${TAG:-ag_reg}"
RUNS="${RUNS:-1}"
AIR="${AIR:-3,0}"
GROUND="${GROUND:-3,2}"
PSI="${PSI:-90}"

cleanup() {
    ps -ef | grep -E '[b]in/px4|[g]z sim' | awk '{print $2}' | xargs -r kill -9
}
trap cleanup EXIT

fail=0
pass=0

for i in $(seq 1 "$RUNS"); do
    LOG="/tmp/${TAG}_sitl_${i}.log"
    RUNLOG="/tmp/${TAG}_run_${i}.log"
    REC="/tmp/${TAG}_rec_${i}"

    echo
    echo "================= 第 $i/$RUNS 次 ================="
    echo "== 清理旧进程 =="
    cleanup
    sleep 2
    rm -f "$PX4/build/px4_sitl_${BOARD}/rootfs/parameters"*.bson
    rm -rf "$REC"

    echo "== 启动 SITL =="
    "$HERE/scripts/run_sitl.sh" > "$LOG" 2>&1 &
    for _ in $(seq 1 90); do
        grep -q "Ready for takeoff" "$LOG" && break
        sleep 1
    done
    if ! grep -q "Ready for takeoff" "$LOG"; then
        echo "❌ SITL 90 s 内未就绪，看 $LOG"
        fail=$((fail + 1))
        continue
    fi
    echo "   SITL 就绪"

    echo "== 跑空地统一任务 =="
    GZ_PARTITION=fold python3 "$HERE/experiments/004-nav/air_ground_mission.py" \
        --air-target "$AIR" --ground-target "$GROUND" --psi "$PSI" \
        --record-dir "$REC" > "$RUNLOG" 2>&1
    rc=$?

    # 只回放关键行，避免刷屏
    grep -E "^  \[|实际落点|地面点目标|判据|✅|❌" "$RUNLOG" | tail -14

    if [[ $rc -eq 0 ]]; then
        pass=$((pass + 1))
        echo "   → 第 $i 次 PASS"
    else
        fail=$((fail + 1))
        echo "   → 第 $i 次 FAIL（rc=$rc，详见 $RUNLOG）"
    fi
    echo "   （仿真日志 $LOG，录制 $REC）"
done

echo
echo "================= 汇总 ================="
echo "  PASS $pass / $RUNS    FAIL $fail / $RUNS"
if [[ $fail -eq 0 ]]; then
    echo "  ✅ 全部通过（判据：着陆 < 0.50 m，地面终点 < 0.30 m）"
    exit 0
fi
echo "  ❌ 有失败次"
exit 1
