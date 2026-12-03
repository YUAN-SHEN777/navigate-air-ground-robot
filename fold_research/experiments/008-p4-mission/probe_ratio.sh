#!/usr/bin/env bash
# 008-B：detour_ratio 翻转实验
#
# 固定起点 (14.5,0) → 目标 (21,0)（地面），只改 gate3 的 y 向宽度 W，
# 观察 SRP 的 selection_reason 何时从 ground_preferred 翻成空中方案。
#
# 理论临界（直线 6.5 m，阈值 detour_ratio=1.8 → 绕行 11.70 m）：W ≈ 8 m
#   W=6 → ratio 1.55 Ground    W=8 → 1.81 Air
#   W=7 → ratio 1.68 Ground    W=10 → 2.09 Air
#
# ⚠️ 每次都必须重启仿真：世界是静态的，改宽度只能重建。
# ⚠️ 重启前必须杀干净 gz 实例，否则多个实例同时发 /clock，
#    日志会刷 "Detected jump back in time"，规划结果不可信。
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CFG="$HERE/config.json"
OUT=/tmp/probe_ratio.log
WORLD=/work/srp/air_ground_robot_simulation/bringup/worlds/p4_mission.sdf
: > "$OUT"

say() { echo "$@" | tee -a "$OUT"; }

set_gate3_width() {
  python3 - "$1" <<'PY'
import json, sys
w = float(sys.argv[1])
p = "/home/yuan/robot air-ground/robot_urdf (4)/fold_research/experiments/008-p4-mission/config.json"
c = json.load(open(p, encoding="utf-8"))
for o in c["world"]["obstacles"]:
    if o.get("gate") == 3:
        o["size"][1] = w
json.dump(c, open(p, "w", encoding="utf-8"), ensure_ascii=False, indent=2)
print(f"  gate3 宽度 → {w} m")
PY
}

cleanup() {
  docker exec srp-jazzy bash -lc \
    "pkill -f '[r]os2 launch'; pkill -f '[c]omponent_container'; \
     ps -ef | grep '[g]z sim -r' | awk '{print \$2}' | xargs -r kill -9" >/dev/null 2>&1
  sleep 3
}

start_stack() {
  cleanup
  docker exec -d srp-jazzy bash -lc "source /opt/ros/jazzy/setup.bash; source /work/srp/install/setup.bash; export GZ_PARTITION=p4probe GZ_IP=127.0.0.1; exec ros2 launch air_ground_robot_bringup simulation.launch.py gui:=false rviz:=false spawn_x:=14.5 spawn_z:=0.1 world:=$WORLD > /tmp/p_sim.log 2>&1"
  for i in $(seq 1 45); do
    sleep 2
    grep -q "Ready for" /tmp/p_sim.log 2>/dev/null && break
    docker exec srp-jazzy bash -lc "grep -q 'Create service' /tmp/p_sim.log" 2>/dev/null && break
  done
  sleep 12
  docker exec -d srp-jazzy bash -lc "source /opt/ros/jazzy/setup.bash; source /work/srp/install/setup.bash; export GZ_PARTITION=p4probe GZ_IP=127.0.0.1; exec ros2 launch air_ground_navigation navigation.launch.py allow_unknown:=true search_timeout:=1.2 takeoff_height:=1.2 > /tmp/p_nav.log 2>&1"
  for i in $(seq 1 40); do
    sleep 2
    if docker exec srp-jazzy bash -lc "grep -q 'Ready / 可发点' /tmp/p_nav.log" 2>/dev/null; then
      break
    fi
  done
  sleep 3
}

probe() {
  local w=$1
  say ""
  say "===== gate3 宽度 W = ${w} m ====="
  set_gate3_width "$w"
  python3 "$HERE/run.py" world --install >/dev/null 2>&1 || { say "  ❌ 世界生成失败"; return; }
  start_stack
  local n_gz
  n_gz=$(docker exec srp-jazzy bash -lc "ps -ef | grep -c '[g]z sim -r'" 2>/dev/null)
  say "  gz 行数(2=1实例): $n_gz"
  local L0
  L0=$(docker exec srp-jazzy bash -lc "wc -l < /tmp/p_nav.log")
  docker exec srp-jazzy bash -lc "source /opt/ros/jazzy/setup.bash; source /work/srp/install/setup.bash; export GZ_PARTITION=p4probe; ros2 topic pub --once /navigation/goal_pose geometry_msgs/msg/PoseStamped '{header: {frame_id: odom}, pose: {position: {x: 21.0, y: 0.0, z: 0.0}, orientation: {x: 0, y: 0, z: 0, w: 1.0}}}'" >/dev/null 2>&1
  sleep 14
  docker exec srp-jazzy bash -lc "tail -n +$((L0+1)) /tmp/p_nav.log | grep -E 'Hybrid A\*:|failed to plan' | head -2" | tee -a "$OUT"
}

say "=================================================================="
say " detour_ratio 翻转实验  起点(14.5,0) → 目标(21,0)  直线 6.5 m"
say " 理论：W=6→1.55 / W=7→1.68 / W=8→1.81 / W=10→2.09，阈值 1.8"
say "=================================================================="

for W in 6 7 8 10; do
  probe "$W"
done

cleanup
say ""
say "=================================================================="
say " 完成。config 的 gate3 宽度已改为最后一个测点 $W m"
say "=================================================================="
