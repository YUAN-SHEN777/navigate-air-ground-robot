#!/usr/bin/env bash
#
# start_gui.sh —— 一条命令把「带界面的仿真」拉起来（含清理）
#
# 做四件事：
#   1) 清掉残留的 PX4 / gz 进程（不清会报 "PX4 server already running"）
#   2) 删 parameters*.bson（PX4 SITL 参数会持久化，带着上一轮的会污染结果）
#   3) 以 HEADLESS=0 启动 SITL（server）
#   4) 等 "Ready for takeoff" 后挂上 GUI 客户端 `gz sim -g`
#
# 用法
#   ./scripts/start_gui.sh          # 启动并等就绪，然后返回（进程留在后台）
#   ./scripts/stop.sh               # 测完关掉
#
# 起来之后另开终端跑任务：
#   cd experiments/004-nav
#   GZ_PARTITION=fold python3 air_ground_mission.py --air-target 3,0 --ground-target 3,2 --psi 90

set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
# shellcheck disable=SC1091
[[ -f "$ROOT/config.env" ]] && source "$ROOT/config.env"
PX4="${PX4:-/home/yuan/PX4-Autopilot}"
BOARD="${BOARD:-fold}"
PARTITION="${GZ_PARTITION:-fold}"
LOG="/tmp/sitl_gui.log"

echo "== 1/4 清理旧进程 =="
"$HERE/stop.sh"

echo "== 2/4 清参数缓存 =="
rm -f "$PX4/build/px4_sitl_${BOARD}/rootfs/parameters"*.bson

echo "== 3/4 启动 SITL（GUI 模式）=="
# setsid：让仿真脱离本终端，脚本退出后依然存活
HEADLESS=0 setsid "$HERE/run_sitl.sh" > "$LOG" 2>&1 &
for i in $(seq 1 90); do
    grep -q "Ready for takeoff" "$LOG" && break
    sleep 1
done
if ! grep -q "Ready for takeoff" "$LOG"; then
    echo "❌ SITL 90 s 内未就绪，看 $LOG"
    exit 2
fi
echo "   SITL 就绪（headless : $(grep -m1 'headless' "$LOG" | tr -d ' ')）"

echo "== 4/4 挂 GUI 窗口 =="
setsid env GZ_PARTITION="$PARTITION" gz sim -g > /tmp/gz_gui.log 2>&1 &
sleep 3
if pgrep -f "gz sim -g" > /dev/null; then
    echo "   GUI 已启动（窗口应该出现在桌面上）"
else
    echo "   ⚠️ GUI 没起来，看 /tmp/gz_gui.log"
fi

echo
echo "现在可以另开终端跑任务；测完执行 $HERE/stop.sh"
