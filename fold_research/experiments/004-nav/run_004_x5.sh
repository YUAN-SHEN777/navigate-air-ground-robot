#!/usr/bin/env bash
# run_004_x5.sh —— 004 飞行→折展→换挡→轮行 的重复性实验
#
# 每轮都【独立重置仿真】（stop.sh + run_sitl.sh），不复用任何上一轮状态：
#   - parameters*.bson 会被 start_gui.sh 清掉；这里用 run_sitl.sh，但 PX4
#     参数只在 build/rootfs 落盘一次，stop.sh 已清进程，故每轮等价冷启动
#   - 起点 / 落点 / 轮行终点全部写死，与 --air-target 3,0 --ground-target 3,2
#     --psi 90 一致
#
# 用法：
#   ./run_004_x5.sh [轮数]        # 默认 5
#
# 产物：results/YYYY-MM-DD_004-x5/runNN/{axis.csv, timeline.json, ground_log.json,
#                                          prop.txt, pose.txt, console.log}
#       results/YYYY-MM-DD_004-x5/summary.txt（每轮 PASS/FAIL 与误差）
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"          # fold_research/
N="${1:-5}"
STAMP="$(date +%Y-%m-%d_%H%M)"
OUT="$HERE/results/${STAMP}_004-x5"
mkdir -p "$OUT"

AIR="3,0"        # 落点 NED
GND="3,2"        # 轮行终点 NED
PSI="90"         # 终点航向（度）
FOLD=34          # 折展角（度）—— 用户指定的原 34°

say() { printf '%s\n' "$*"; }

say "输出目录：$OUT"
say "轮数：$N   落点=$AIR  轮行终点=$GND  ψ=$PSI°  折展=$FOLD°"
say ""

for i in $(seq 1 "$N"); do
  RUN="$OUT/run$(printf '%02d' "$i")"
  mkdir -p "$RUN"
  say "════════ 第 $i/$N 轮 ════════"

  # ---- 1) 独立重置仿真 ----
  "$ROOT/scripts/stop.sh" >/dev/null 2>&1
  WORLD=airground HEADLESS=1 setsid "$ROOT/scripts/run_sitl.sh" \
      > "$RUN/sitl.log" 2>&1 &
  ok=0
  for _ in $(seq 1 100); do
    if grep -q "Ready for takeoff" "$RUN/sitl.log" 2>/dev/null; then ok=1; break; fi
    sleep 1
  done
  if [[ "$ok" != "1" ]]; then
    say "  ❌ 仿真未就绪，跳过本轮"
    echo "SITL_NOT_READY" > "$RUN/STATUS"
    continue
  fi
  say "  仿真就绪"

  # ---- 2) 跑任务（记录目录 = 本轮目录，Recorder 会往里写 pose.txt/prop.txt）----
  ( cd "$HERE" && GZ_PARTITION=fold timeout 400 python3 air_ground_mission.py \
      --air-target "$AIR" --ground-target "$GND" --psi "$PSI" \
      --fold-deg "$FOLD" --record-dir "$RUN" ) > "$RUN/console.log" 2>&1
  rc=$?

  # ---- 3) 判读 ----
  if grep -q "✅ PASS" "$RUN/console.log"; then
    echo "PASS" > "$RUN/STATUS"
    say "  ✅ PASS"
  else
    echo "FAIL(rc=$rc)" > "$RUN/STATUS"
    say "  ❌ FAIL（rc=$rc，见 console.log）"
  fi
  grep -E "实际落点（真值）|地面点目标|判据|任务中止|❌" "$RUN/console.log" | tail -5

  # 每轮结束关掉仿真，保证下一轮是冷启动
  "$ROOT/scripts/stop.sh" >/dev/null 2>&1
  sleep 2
done

# ---- 4) 汇总 ----
SUM="$OUT/summary.txt"
{
  say "004 飞行→折展→换挡→轮行 重复性实验"
  say "时间：$STAMP   轮数：$N"
  say "固定条件：落点 NED=$AIR，轮行终点 NED=$GND，ψ=$PSI°，折展 $FOLD°"
  say ""
  printf '%-8s %-10s %-14s %-14s %-12s %s\n' 轮次 状态 落点误差/m 轮行终点误差/m 航向差/deg 备注
  say "──────────────────────────────────────────────────────────────────────────────"
  for i in $(seq 1 "$N"); do
    RUN="$OUT/run$(printf '%02d' "$i")"
    st="$(cat "$RUN/STATUS" 2>/dev/null || echo MISSING)"
    land="$(grep -oE '实际落点（真值）.*误差 [0-9.]+' "$RUN/console.log" 2>/dev/null | grep -oE '[0-9.]+$' | tail -1)"
    gerr="$(grep -oE '地面点目标.*误差 [0-9.]+' "$RUN/console.log" 2>/dev/null | grep -oE '误差 [0-9.]+' | grep -oE '[0-9.]+' | tail -1)"
    yerr="$(grep -oE '航向差 [-+0-9.]+°' "$RUN/console.log" 2>/dev/null | grep -oE '[-+0-9.]+' | tail -1)"
    note=""
    [[ -z "$land" && -z "$gerr" ]] && note="(见 console.log)"
    printf '%-8s %-10s %-14s %-14s %-12s %s\n' \
      "$i" "${st%%(*}" "${land:--}" "${gerr:--}" "${yerr:--}" "$note"
  done
  say ""
  npass=$(grep -l '^PASS' "$OUT"/run*/STATUS 2>/dev/null | wc -l)
  say "完成全程：$npass / $N"
} > "$SUM"

say ""
say "════════ 汇总 ════════"
cat "$SUM"
say ""
say "同轴四路（折展角/接触/桨端/轮端）可逐轮看："
say "  python3 $HERE/analyze_axis.py $OUT/run*"
