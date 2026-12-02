#!/usr/bin/env bash
#
# install_sim_plugin.sh —— 编译并安装 AirGroundMux 仿真插件（幂等）
#
# 做的事：
#   ① cmake 配置 + 编译 gz_plugins/airground_mux → build/libairground_mux.so
#   ② 把 .so 复制到  $PX4/Tools/simulation/gz/models/airground/
#   ③ 检查 model.sdf 里 mux 插件的 filename 是否指向该 .so（路径必须匹配）
#
# 用法：
#   ./install_sim_plugin.sh
#   PX4_DIR=/path/to/PX4 ./install_sim_plugin.sh
#
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC="$HERE/gz_plugins/airground_mux"
PX4="${PX4_DIR:-${1:-$HOME/PX4-Autopilot}}"
MODEL_DIR="$PX4/Tools/simulation/gz/models/airground"
SO="$MODEL_DIR/libairground_mux.so"

ok()   { printf '  \033[32m✅\033[0m %s\n' "$*"; }
warn() { printf '  \033[33m⚠️ \033[0m %s\n' "$*"; }
die()  { printf '  \033[31m❌\033[0m %s\n' "$*" >&2; exit 1; }

echo "=============================================================="
echo "安装 AirGroundMux 仿真插件（空-地机械切换）"
echo "  PX4  : $PX4"
echo "=============================================================="

[ -d "$SRC" ] || die "找不到插件源码目录 $SRC"
[ -d "$PX4/Tools/simulation/gz/models" ] || die "找不到 PX4 的 gz models 目录"

# ── ① 编译 ────────────────────────────────────────────────────
cmake -S "$SRC" -B "$SRC/build" -DCMAKE_BUILD_TYPE=Release > /tmp/agmux_cmake.log 2>&1 \
	|| { tail -20 /tmp/agmux_cmake.log; die "cmake 配置失败"; }
cmake --build "$SRC/build" -j4 > /tmp/agmux_build.log 2>&1 \
	|| { tail -30 /tmp/agmux_build.log; die "编译失败"; }
ok "编译完成：$SRC/build/libairground_mux.so"

# ── ② 复制 .so ───────────────────────────────────────────────
mkdir -p "$MODEL_DIR"
cp "$SRC/build/libairground_mux.so" "$SO"
ok "已复制 → $SO"

# ── ③ 校验 model.sdf 里的路径 ───────────────────────────────
MODEL_SDF="$MODEL_DIR/model.sdf"

if [ -f "$MODEL_SDF" ]; then
	if grep -q "filename='$SO'" "$MODEL_SDF"; then
		ok "model.sdf 里的 mux 路径正确"

	elif grep -q "AirGroundMux" "$MODEL_SDF"; then
		warn "model.sdf 里有 AirGroundMux，但 filename 不是 $SO"
		warn "请把 model.sdf 里 <plugin ... filename='...'> 改成上面这个绝对路径"

	else
		warn "model.sdf 里没有 AirGroundMux 插件 —— 插件不会被加载！"
		warn "把 px4_changes/gz/airground/model.sdf 里对应的 <plugin> 段拷过去"
	fi

	if grep -q "<commandSubTopic>command/prop_speed</commandSubTopic>" "$MODEL_SDF"; then
		ok "桨的订阅话题已改为 command/prop_speed"

	elif grep -q "<commandSubTopic>command/motor_speed</commandSubTopic>" "$MODEL_SDF"; then
		warn "桨还在订阅 command/motor_speed —— mux 发到 prop_speed 会没人收！"
		warn "把 4 处 <commandSubTopic>command/motor_speed</commandSubTopic> 改成 command/prop_speed"

	else
		warn "没找到桨的 commandSubTopic，请人工检查"
	fi
else
	warn "$MODEL_SDF 不存在（先按 README 安装模型）"
fi

echo
echo "── 下一步 ─────────────────────────────────────────────────"
echo "  make -C $PX4 px4_sitl gz_airground"
echo "  # 启动后检查插件是否加载："
echo "  #   日志里应有 [AirGroundMux] 摆臂关节 'servo_0' ..."
echo "  #   gz topic -l | grep prop_speed"
