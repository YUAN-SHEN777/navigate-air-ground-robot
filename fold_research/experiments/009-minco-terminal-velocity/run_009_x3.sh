#!/usr/bin/env bash
# run_009_x3.sh —— 009 带速触地的实际触地速度（同一落点跑 3 次）
#
# 轨迹：沿用已验证的 MINCO 进近轨迹（终端速度 0.36 水平 / -0.08 法向），
#       由 007 的 capture 用 touchdown_h_speed:=0.36 / touchdown_v_speed:=0.08 规划。
# 每轮：独立重置仿真（stop.sh + full_chain 自起），全程录 Gazebo 真值流。
#
# 为什么必须录真值：EKF 在折展后高度不可信；指令速度与实测可差 4~5 倍
# （实测指令 -0.084 → 实测 -0.392 m/s）。
#
# 用法：
#   ./run_009_x3.sh [轮数] [轨迹路径]
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"                 # fold_research/
N="${1:-3}"
PLAN="${2:-$ROOT/experiments/007-srp-bridge/results/2026-12-05_srp_maze/capture/plan_land.yaml}"
STAMP="$(date +%Y-%m-%d_%H%M)"
OUT="$HERE/results/${STAMP}_009-x${N}"
mkdir -p "$OUT"

say() { printf '%s\n' "$*"; }

say "输出目录：$OUT"
say "轮数：$N"
say "轨迹：$PLAN"
say ""

if [[ ! -f "$PLAN" ]]; then
  say "❌ 找不到轨迹：$PLAN"
  exit 2
fi

for i in $(seq 1 "$N"); do
  RUN="$OUT/run$(printf '%02d' "$i")"
  mkdir -p "$RUN"
  say "════════ 第 $i/$N 轮 ════════"

  # ---- 1) 独立重置 ----
  "$ROOT/scripts/stop.sh" >/dev/null 2>&1
  sleep 2

  # ---- 2) 先起 Gazebo 真值流（必须在仿真起来后、任务开始前）----
  #     full_chain 自己会起仿真，所以先起 full_chain，再等 pose 话题出现后挂流。
  ( cd "$ROOT/experiments/007-srp-bridge" && \
    GZ_PARTITION=fold timeout 420 python3 full_chain.py \
      --plan-land "$PLAN" --skip-ground --world airground \
      ) > "$RUN/console.log" 2>&1 &
  FCPID=$!

  # 等世界出现后立刻开录（最多 90 s）
  for _ in $(seq 1 90); do
    if GZ_PARTITION=fold timeout 5 gz topic -l 2>/dev/null | grep -q '/world/airground/pose/info'; then
      break
    fi
    sleep 1
  done
  ( GZ_PARTITION=fold stdbuf -oL gz topic -e -t /world/airground/pose/info \
      > "$RUN/pose.txt" 2>/dev/null ) &
  POSEPID=$!
  say "  真值流已挂上（pose.txt）"

  wait $FCPID
  rc=$?
  sleep 1
  kill -TERM $POSEPID 2>/dev/null
  sleep 0.3
  kill -9 $POSEPID 2>/dev/null

  say "  full_chain rc=$rc"
  # full_chain 固定把逐帧日志写 results/latest/，拷进本轮目录留档
  cp "$ROOT/experiments/007-srp-bridge/results/latest/track_full_chain.csv" \
     "$RUN/" 2>/dev/null || true
  grep -E '触地：|触地（|实测|折展完成|直行结果' "$RUN/console.log" | tail -5

  # ---- 3) 真值触地速度 ----
  if [[ -s "$RUN/pose.txt" ]]; then
    python3 "$HERE/touchdown_speed.py" "$RUN/pose.txt" > "$RUN/touchdown.txt" 2>&1
    grep -E '水平速度|法向速度|接触后|首次接触|RESULT' "$RUN/touchdown.txt" | sed 's/^/  /'
  else
    say "  ⚠️ pose.txt 为空，跳过真值分析"
  fi

  "$ROOT/scripts/stop.sh" >/dev/null 2>&1
  sleep 2
done

# ---- 4) 汇总 ----
SUM="$OUT/summary.txt"
{
  say "009 带速触地：实际触地速度（Gazebo 真值）"
  say "时间：$STAMP   轮数：$N"
  say "轨迹终端速度：水平 0.36 / 法向 -0.08 m/s"
  say ""
  printf '%-6s %-10s %-12s %-12s %-14s %s\n' 轮次 水平实测 法向实测 接触后0.5s 触地时刻 判定
  say "────────────────────────────────────────────────────────────────────────────────"
  for i in $(seq 1 "$N"); do
    RUN="$OUT/run$(printf '%02d' "$i")"
    r="$(grep -oE 'RESULT h=[-0-9.]+ vz=[-+0-9.]+ post=[-0-9.]+ t_touch=[0-9.]+' "$RUN/touchdown.txt" 2>/dev/null | tail -1)"
    h="$(printf '%s' "$r" | sed -n 's/.*h=\([-0-9.]*\).*/\1/p')"
    vz="$(printf '%s' "$r" | sed -n 's/.*vz=\([-+0-9.]*\).*/\1/p')"
    po="$(printf '%s' "$r" | sed -n 's/.*post=\([-0-9.]*\).*/\1/p')"
    tt="$(printf '%s' "$r" | sed -n 's/.*t_touch=\([0-9.]*\).*/\1/p')"
    verdict="-"
    if [[ -n "$h" && -n "$vz" ]]; then
      # 判据：水平 0.36±0.05，法向 |vz| <= 0.08
      okh=$(awk -v v="$h" 'BEGIN{print (v>=0.31 && v<=0.41)?1:0}')
      okv=$(awk -v v="$vz" 'BEGIN{print (v>=-0.08 && v<=0.0)?1:0}')
      if [[ "$okh" == "1" && "$okv" == "1" ]]; then verdict="PASS"; else
        [[ "$okh" != "1" ]] && verdict="水平超差"
        [[ "$okv" != "1" ]] && verdict="${verdict}+法向超差"
      fi
    fi
    printf '%-6s %-10s %-12s %-12s %-14s %s\n' \
      "$i" "${h:---}" "${vz:---}" "${po:---}" "${tt:---}" "$verdict"
  done
} > "$SUM"

say ""
say "════════ 汇总 ════════"
cat "$SUM"
