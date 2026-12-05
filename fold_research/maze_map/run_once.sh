#!/bin/bash
# 单次离线规划：player 播点云/odom -> 启动 SRP -> 发布目标 -> 抓 DBG 输出
# 用法: run_once.sh <goal_x> <goal_y> <goal_z>
set +u
GX=${1:-5.4}
GY=${2:-4.2}
GZ=${3:-0.0}
OUT=/work/maze_map/last_run.log
: > "$OUT"

source /opt/ros/jazzy/setup.bash
source /work/srp/install/setup.bash

pkill -f player.py >/dev/null 2>&1
pkill -f navigation.launch >/dev/null 2>&1
pkill -f component_container_mt >/dev/null 2>&1
pkill -f lifecycle_manager >/dev/null 2>&1
sleep 1

MAZE_ODOM_Z=${ODOM_Z:-0.12} python3 /work/maze_map/player.py >> "$OUT" 2>&1 &
PLPID=$!
sleep 3

ros2 launch air_ground_navigation navigation.launch.py \
  use_sim_time:=false allow_unknown:=true search_timeout:=120.0 takeoff_height:=0.12 \
  touchdown_h_speed:=0.36 touchdown_v_speed:=0.08 touchdown_runway:=0.5 \
  >> "$OUT" 2>&1 &
LAPID=$!
sleep 12

# ★ 先起订阅再发目标：规划只在收到 goal 时发布一次，
#   事后 echo 会错过（volatile QoS，历史不保留）。
timeout 400 ros2 topic echo --once /navigation/minco_trajectory \
  > /work/maze_map/plan_new.yaml 2>> "$OUT" &
ECHPID=$!
sleep 3
ros2 topic pub --once /navigation/goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: odom}, pose: {position: {x: $GX, y: $GY, z: $GZ}, orientation: {w: 1.0}}}" \
  >> "$OUT" 2>&1
wait $ECHPID >/dev/null 2>&1
sleep 1

kill -INT $LAPID >/dev/null 2>&1
sleep 3
kill -9 $LAPID $PLPID >/dev/null 2>&1
pkill -9 -f component_container_mt >/dev/null 2>&1
pkill -9 -f lifecycle_manager >/dev/null 2>&1
pkill -9 -f player.py >/dev/null 2>&1
echo "=== DONE ===" >> "$OUT"
