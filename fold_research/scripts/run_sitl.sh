#!/usr/bin/env bash
# 用独立构建配置启动折展研究仿真。
# 关键：rcS 会按 "<编号>_${MODEL}" 自动匹配 airframe，无需设置 PX4_SYS_AUTOSTART。
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"

# shellcheck disable=SC1091
[[ -f "$ROOT/config.env" ]] && source "$ROOT/config.env"

PX4="${PX4:-/home/yuan/PX4-Autopilot}"
BOARD="${BOARD:-fold}"
MODEL="${MODEL:-gz_airground}"
WORLD="${WORLD:-airground}"
AUTOSTART="${AUTOSTART:-}"
PARTITION="${GZ_PARTITION:-fold}"
HEADLESS="${HEADLESS:-1}"
AIR_DST="$PX4/ROMFS/px4fmu_common/init.d-posix/airframes"

[[ -d "$PX4" ]] || { echo "错误: 找不到 PX4: $PX4" >&2; exit 1; }
[[ -f "$PX4/boards/px4/sitl/${BOARD}.px4board" ]] || {
	echo "错误: 缺 boards/px4/sitl/${BOARD}.px4board，先运行 ./scripts/install.sh" >&2
	exit 1
}

if [[ -n "$AUTOSTART" ]]; then
	AIR_NAME="$(ls "$AIR_DST" 2>/dev/null | grep -E "^${AUTOSTART}_" | head -1)"
	[[ -n "$AIR_NAME" ]] || {
		echo "错误: 找不到 ${AUTOSTART}_* 的 airframe，先运行 ./scripts/install.sh" >&2
		exit 1
	}
	SRC="SYS_AUTOSTART=${AUTOSTART} (显式)"
else
	AIR_NAME="$(ls "$AIR_DST" 2>/dev/null \
		| sed -n "s/^\([0-9][0-9]*\)_${MODEL}\$/\1/p" | head -1)"
	[[ -n "$AIR_NAME" ]] || {
		echo "错误: 没有找到名为 <编号>_${MODEL} 的 airframe 文件" >&2
		exit 1
	}
	SRC="SYS_AUTOSTART=${AIR_NAME} (按模型名匹配)"
fi

cat <<EOF
build dir : $PX4/build/px4_sitl_${BOARD}
model     : ${MODEL}
airframe  : ${AIR_NAME}   (${SRC})
world     : ${WORLD}
partition : ${PARTITION}
headless  : ${HEADLESS}
EOF

cd "$PX4"
GZ_PARTITION="$PARTITION" \
PX4_GZ_WORLD="$WORLD" \
PX4_SYS_AUTOSTART="${AUTOSTART:-$AIR_NAME}" \
HEADLESS="$HEADLESS" \
	make "px4_sitl_${BOARD}" "$MODEL"
