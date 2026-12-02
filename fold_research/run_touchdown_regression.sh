#!/usr/bin/env bash
#
# run_touchdown_regression.sh —— 触地全流程回归（守住「折展反升」不复现）
#
# 用法：
#   ./run_touchdown_regression.sh            # 跑一次完整触地 + 判据
#   TAG=mytest ./run_touchdown_regression.sh # 换标签，日志/录制另存
#
# 返回码：0 = 全部判据通过；1 = 有失败项；2 = 仿真没起来
#
# 背景（为什么需要这条回归）：
#   2026-12 发现 model.sdf 的 imu_sensor.update_rate=250（4 ms）与物理步长
#   1 ms 不匹配，折展这类大冲击事件下加速度计混叠，积分出 +0.35 m/s 的假
#   「下降」速度 → EKF vz 符号反向 → 速度环反着加油门 → 机身反升 1.5 m
#   → 模态切不进地面。已改成 1000 Hz。
#   这条回归负责「别退回去」：任何人把 update_rate 改回 250 都会被它抓到。
#
# 注意：本脚本会重启 SITL，并删除 parameters*.bson（PX4 SITL 参数会持久化，
#       不清会让下一次运行带着上一次的参数）。

set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4="${PX4_DIR:-$HOME/PX4-Autopilot}"
BOARD="${BOARD:-fold}"
TAG="${TAG:-td_reg}"
LOG="/tmp/${TAG}_sitl.log"
REC="/tmp/${TAG}_rec"

cleanup() {
    ps -ef | grep -E '[b]in/px4|[g]z sim' | awk '{print $2}' | xargs -r kill -9
}
trap cleanup EXIT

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
    exit 2
fi
echo "   SITL 就绪"

echo "== 跑触地 =="
GZ_PARTITION=fold python3 "$HERE/experiments/001-touchdown/fold_touchdown_test.py" \
    --speed 0.5 --fold-deg 34 --fold-h 0.45 \
    --fold-descent 0 --fold-shape trap --fold-s 0.70 --fold-quant 0 \
    --record-dir "$REC" --px4-log "$LOG"
rc_run=$?

ULOG=$(ls -t "$PX4"/build/px4_sitl_${BOARD}/rootfs/log/*/*.ulg 2>/dev/null | head -1)
if [[ -z "$ULOG" ]]; then
    echo "❌ 找不到 ULog"
    exit 2
fi

echo
echo "== 回归判据 =="
python3 "$HERE/experiments/001-touchdown/touchdown_regression.py" "$ULOG" --px4-log "$LOG"
rc_reg=$?

echo
echo "  触地脚本返回码 = $rc_run  （0=正常）"
exit "$rc_reg"
