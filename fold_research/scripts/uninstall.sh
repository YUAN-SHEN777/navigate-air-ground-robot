#!/usr/bin/env bash
# 完全撤除折展研究对 PX4 的所有改动，使其回到 install 之前的状态。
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

BOARD_CFG="$PX4/boards/px4/sitl/${BOARD}.px4board"
AIR_DST="$PX4/ROMFS/px4fmu_common/init.d-posix/airframes"
AIR_LIST="$AIR_DST/CMakeLists.txt"

echo "[1/4] airframe"
if compgen -G "$ROOT/px4/airframes/*" > /dev/null; then
	for f in "$ROOT"/px4/airframes/*; do
		name="$(basename "$f")"
		log "移除 $name"
		run rm -f "$AIR_DST/$name"
		if grep -qxE "[[:space:]]+${name}$" "$AIR_LIST"; then
			run sed -i "\|^[[:space:]]*${name}\$|d" "$AIR_LIST"
			log "  已删除登记行"
		fi
	done
fi

echo "[2/4] 研究模块"
if [[ -s "$ROOT/px4/modules.txt" ]]; then
	while IFS= read -r name; do
		[[ -z "$name" || "$name" == \#* ]] && continue
		log "移除 src/modules/$name"
		run rm -rf "${PX4:?}/src/modules/$name"
	done < "$ROOT/px4/modules.txt"
fi

echo "[3/4] Gazebo 模型"
if [[ -d "$ROOT/gz/models" ]] && compgen -G "$ROOT/gz/models/*/" > /dev/null; then
	for d in "$ROOT"/gz/models/*/; do
		[[ -d "$d" ]] || continue
		name="$(basename "$d")"
		log "移除 models/$name"
		run rm -rf "${PX4:?}/Tools/simulation/gz/models/$name"
	done
fi

echo "[4/4] board config"
if [[ -f "$BOARD_CFG" ]]; then
	log "移除 $(basename "$BOARD_CFG")"
	run rm -f "$BOARD_CFG"
else
	log "不存在，跳过"
fi

echo
echo "撤除完成。可运行 ./scripts/check_isolation.sh 与基线对比确认。"
echo "提示：build/px4_sitl_${BOARD} 不会被删除（约 10 GB），需要时手动 rm -rf。"
