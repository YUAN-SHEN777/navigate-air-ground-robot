#!/usr/bin/env bash
#
# install_ground_drive.sh —— 把 ground_drive 模块安装进 PX4 源码树（幂等）
#
# 做的事（只有三件，全部「先查再写」，重复执行不会重复插入）：
#   ① cp  ground_drive/  →  $PX4/src/modules/ground_drive/
#   ② 往 board 里补一行   CONFIG_MODULES_GROUND_DRIVE=y（按字母序插入）
#   ③ 检查 airframe 里有没有 `ground_drive start`，没有就提示修法
#
# 用法：
#   ./install_ground_drive.sh                    # 默认 $HOME/PX4-Autopilot
#   PX4_DIR=/path/to/PX4 ./install_ground_drive.sh
#   ./install_ground_drive.sh /path/to/PX4
#
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC_DIR="$HERE/ground_drive"
PX4="${PX4_DIR:-${1:-$HOME/PX4-Autopilot}}"

BOARD="$PX4/boards/px4/sitl/default.px4board"
AIRFRAME="$PX4/ROMFS/px4fmu_common/init.d-posix/airframes/4030_gz_airground"
DST_DIR="$PX4/src/modules/ground_drive"
BOARD_LINE='CONFIG_MODULES_GROUND_DRIVE=y'

ok()   { printf '  \033[32m✅\033[0m %s\n' "$*"; }
warn() { printf '  \033[33m⚠️ \033[0m %s\n' "$*"; }
info() { printf '     %s\n' "$*"; }
die()  { printf '  \033[31m❌\033[0m %s\n' "$*" >&2; exit 1; }

echo "=============================================================="
echo "安装 ground_drive 模块（外部模式 · 地面驱动）"
echo "  PX4 : $PX4"
echo "=============================================================="

[ -d "$SRC_DIR" ] || die "找不到源码目录 $SRC_DIR"
[ -d "$PX4/src/modules" ] || die "找不到 PX4 源码树（$PX4/src/modules）——用 PX4_DIR=... 指定路径"

# ── ① 模块源码 ────────────────────────────────────────────────
mkdir -p "$DST_DIR"
cp "$SRC_DIR"/* "$DST_DIR"/
ok "复制模块 → src/modules/ground_drive/  （$(ls -1 "$SRC_DIR" | wc -l) 个文件）"

# ── ② board 配置 ─────────────────────────────────────────────
[ -f "$BOARD" ] || die "找不到板级配置 $BOARD"

if grep -qxF "$BOARD_LINE" "$BOARD"; then
	ok "board 已含 $BOARD_LINE（无需改动）"
else
	# 插到第一个「比它大」的 CONFIG_MODULES_ 行之前，保持字母序
	awk -v line="$BOARD_LINE" '
		!done && /^CONFIG_MODULES_/ && $0 > line { print line; done = 1 }
		{ print }
		END { if (!done) print line }
	' "$BOARD" > "$BOARD.tmp"
	mv "$BOARD.tmp" "$BOARD"
	ok "board +1 行：$BOARD_LINE"
fi

# ── ③ airframe 检查 ──────────────────────────────────────────
if [ -f "$AIRFRAME" ]; then
	if grep -q 'ground_drive start' "$AIRFRAME"; then
		ok "airframe 已含 ground_drive start"
	else
		warn "airframe 缺少 ground_drive start —— 模块不会被启动！"
		info "修法（推荐）：手工追加一行（不要重跑生成器，那个脚本还不知道 mux 插件）"
		info "    echo 'ground_drive start' >> \"$AIRFRAME\""
		info "⚠️ build_px4_model.py 重新生成会丢掉 AirGroundMux 插件段"
		info "   和桨的 command/prop_speed 话题，需随后重跑 install_sim_plugin.sh 校验"
	fi
else
	warn "PX4 里还没有 4030_gz_airground（先按 README 装 airframe / 模型 / 世界）"
fi

# ── ④ 汇总 ──────────────────────────────────────────────────
echo
echo "── PX4 侧改动（应当只有这些）────────────────────────────────"
if git -C "$PX4" rev-parse --git-dir >/dev/null 2>&1; then
	git -C "$PX4" status --porcelain -- \
		src/modules/ground_drive \
		boards/px4/sitl/default.px4board \
		ROMFS/px4fmu_common/init.d-posix/airframes 2>/dev/null \
		| sed 's/^/     /' || true
	git -C "$PX4" diff --stat -- boards/px4/sitl/default.px4board 2>/dev/null | sed 's/^/     /' || true
else
	info "（$PX4 不是 git 仓库，跳过 diff）"
fi

echo
echo "── 下一步 ─────────────────────────────────────────────────"
echo "  1) 编译："
echo "       cd $PX4 && make px4_sitl gz_airground"
echo "  2) 启动后验证（Gate 1）："
echo "       pxh> ground_drive status          # 应打印 registered: yes + mode_id"
echo "       pxh> commander status             # 模式列表里应出现 GROUND_DRIVE"
echo "       pxh> listener register_ext_component_reply"
echo
