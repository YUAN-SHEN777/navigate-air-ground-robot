#!/usr/bin/env bash
# 把折展研究产物以「只增不改」的方式安装到 PX4。
# 原则：不改 src/ 既有文件，不改 default.px4board，新模块只写进 fold.px4board。
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"

# shellcheck disable=SC1091
[[ -f "$ROOT/config.env" ]] && source "$ROOT/config.env"

PX4="${PX4:-/home/yuan/PX4-Autopilot}"
BOARD="${BOARD:-fold}"
DRY="${DRY_RUN:-0}"

log() { printf '  %s\n' "$*"; }
run() { if [[ "$DRY" == 1 ]]; then log "[dry] $*"; else "$@"; fi; }
die() { printf '错误: %s\n' "$*" >&2; exit 1; }

[[ -d "$PX4/.git" ]] || die "不是 PX4 源码树: $PX4"
[[ -f "$PX4/boards/px4/sitl/default.px4board" ]] || die "缺 boards/px4/sitl/default.px4board"

BOARD_CFG="$PX4/boards/px4/sitl/${BOARD}.px4board"
AIR_DST="$PX4/ROMFS/px4fmu_common/init.d-posix/airframes"
AIR_LIST="$AIR_DST/CMakeLists.txt"

# ---------------------------------------------------------------- 1 board
echo "[1/4] 独立 board config"
if [[ -f "$BOARD_CFG" ]]; then
	log "已存在，不动: $(basename "$BOARD_CFG")"
else
	log "从 default 复制 → $(basename "$BOARD_CFG")"
	run cp "$PX4/boards/px4/sitl/default.px4board" "$BOARD_CFG"
fi

# ---------------------------------------------------------------- 2 modules
echo "[2/4] 研究模块"
if [[ -s "$ROOT/px4/modules.txt" ]]; then
	while IFS= read -r name; do
		[[ -z "$name" || "$name" == \#* ]] && continue
		src="$ROOT/px4/modules/$name"
		dst="$PX4/src/modules/$name"
		[[ -d "$src" ]] || die "缺少目录 px4/modules/$name"

		log "同步 $name → src/modules/$name"
		run mkdir -p "$dst"
		run cp -a "$src/." "$dst/"

		sym="CONFIG_MODULES_$(printf '%s' "$name" | tr 'a-z' 'A-Z' | tr '-' '_')=y"
		if [[ -f "$BOARD_CFG" ]] && grep -qxF "$sym" "$BOARD_CFG"; then
			log "  board 已含 $sym"
		else
			log "  追加 $sym（只进 fold，不进 default）"
			run bash -c "printf '%s\n' '$sym' >> $(printf '%q' "$BOARD_CFG")"
		fi
	done < "$ROOT/px4/modules.txt"
else
	log "modules.txt 为空，跳过"
fi

# ---------------------------------------------------------------- 3 airframes
echo "[3/4] 研究 airframe"
if compgen -G "$ROOT/px4/airframes/*" > /dev/null; then
	for f in "$ROOT"/px4/airframes/*; do
		[[ -f "$f" ]] || continue
		name="$(basename "$f")"
		log "复制 $name"
		run cp "$f" "$AIR_DST/$name"

		if grep -qxE "[[:space:]]*${name}[[:space:]]*$" "$AIR_LIST"; then
			log "  已登记"
		elif grep -qxE "[[:space:]]*4030_gz_airground[[:space:]]*$" "$AIR_LIST"; then
			run sed -i "/^[[:space:]]*4030_gz_airground[[:space:]]*\$/a\\$(printf '\t')$name" "$AIR_LIST"
			log "  已插入登记行（该文件是显式清单，非 glob）"
		else
			log "  ⚠ 请手动把 $name 加入 $AIR_LIST"
		fi
	done
else
	log "px4/airframes 为空，跳过"
fi

# ---------------------------------------------------------------- 4 gz models
echo "[4/4] Gazebo 模型"
if [[ -d "$ROOT/gz/models" ]] && compgen -G "$ROOT/gz/models/*/" > /dev/null; then
	for d in "$ROOT"/gz/models/*/; do
		[[ -d "$d" ]] || continue
		name="$(basename "$d")"
		log "同步 models/$name"
		run mkdir -p "$PX4/Tools/simulation/gz/models/$name"
		run cp -a "$d." "$PX4/Tools/simulation/gz/models/$name/"
	done
else
	log "gz/models 为空，跳过"
fi

echo
echo "完成。只新增文件 + airframe 清单 +1 行，未改动任何 PX4 既有源码。"
echo "构建并运行：./scripts/run_sitl.sh"

if [[ "$DRY" == 1 ]]; then
	echo "（DRY_RUN=1，以上均未真正执行）"
fi
