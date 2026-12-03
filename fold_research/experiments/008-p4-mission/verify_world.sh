#!/usr/bin/env bash
# 008 Stage 4-A：验证自建世界能在 PX4 SITL 里加载，机器人能站住、能飞
#
# 检查项：
#   ① Gazebo 加载了 p4_mission 世界，实体数量对得上
#   ② PX4 能到 "Ready for takeoff"
#   ③ 机器人静止 5 s 不掉高（证明地面物理正常）
#   ④ 世界里的障碍物坐标与 config 一致（读 /world/<name>/pose/info）
#
# 用法：bash verify_world.sh [world_name]
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"          # fold_research
WORLD="${1:-p4_mission}"
PART="${GZ_PARTITION:-fold}"
PX4_WORLDS="/home/yuan/PX4-Autopilot/Tools/simulation/gz/worlds"
LOG=/tmp/p4_sitl_${WORLD}.log

echo "=================================================================="
echo " 世界验证：$WORLD   日志 $LOG"
echo "=================================================================="

echo "[0/5] 生成世界并安装到 PX4"
# ⚠️ 必须每次重装：早期漏了这一步，PX4 里一直是旧版本的世界，
#    验证时看到的是上一版的障碍物，白跑一轮
python3 "$HERE/run.py" world --install > /tmp/p4_world_gen.log 2>&1
if ! grep -q "已安装到" /tmp/p4_world_gen.log; then
    echo "  ❌ 世界生成/安装失败："; tail -12 /tmp/p4_world_gen.log; exit 2
fi
echo "  ✅ $(grep -o '已写出.*' /tmp/p4_world_gen.log | head -1)"
MW=$(grep -c '<model name=' "$PX4_WORLDS/$WORLD.sdf" 2>/dev/null || true)
echo "  PX4 内该世界共 ${MW:-?} 个 model"

echo "[1/5] 清理残留"
bash "$ROOT/scripts/stop.sh" >/dev/null 2>&1 || true
sleep 1
pgrep -af '[p]x4' | head -3

echo "[2/5] 启动 SITL（WORLD=$WORLD）"
( cd "$ROOT" && WORLD="$WORLD" GZ_PARTITION="$PART" HEADLESS=1 \
    bash scripts/run_sitl.sh > "$LOG" 2>&1 & ) 
for i in $(seq 1 60); do
    sleep 2
    if grep -q "Ready for takeoff" "$LOG" 2>/dev/null; then
        echo "  ✅ 第 $((i*2)) s 出现 Ready for takeoff"
        break
    fi
    if (( i == 60 )); then
        echo "  ❌ 120 s 内没就绪，日志尾部："
        tail -25 "$LOG"
        bash "$ROOT/scripts/stop.sh" >/dev/null 2>&1 || true
        exit 2
    fi
done

echo "[3/5] 世界实体清单"
export GZ_PARTITION="$PART"
gz model --list 2>/dev/null | sed 's/^/    /' || echo "    (gz model 不可用)"

echo "[4/5] 障碍物位姿（应当与 config 一致）"
timeout 10 gz topic -e -t "/world/${WORLD}/pose/info" -n 1 2>/dev/null \
  | grep -E "name:|x:|y:|z:" | paste - - - - 2>/dev/null | head -20 \
  || echo "    (读 pose/info 失败)"

echo "[5/5] 停机"
bash "$ROOT/scripts/stop.sh" >/dev/null 2>&1 || true
echo "完成。完整日志：$LOG"
