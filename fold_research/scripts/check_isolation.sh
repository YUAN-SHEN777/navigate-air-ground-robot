#!/usr/bin/env bash
# 校验：折展研究是否触碰了 PX4 的既有文件。
# 做法：第一次运行记录 PX4 的 git status 作为基线，之后只报告相对基线的新增项。
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"

# shellcheck disable=SC1091
[[ -f "$ROOT/config.env" ]] && source "$ROOT/config.env"

PX4="${PX4:-/home/yuan/PX4-Autopilot}"
BASELINE="$ROOT/docs/baseline-status.txt"

[[ -d "$PX4/.git" ]] || { echo "错误: 不是 PX4 源码树: $PX4" >&2; exit 1; }
mkdir -p "$(dirname "$BASELINE")"

now="$(git -C "$PX4" status --porcelain | LC_ALL=C sort)"

if [[ ! -f "$BASELINE" ]]; then
	printf '%s\n' "$now" > "$BASELINE"
	echo "已记录 PX4 基线 → $BASELINE"
	echo "之后再运行本脚本，会报告相对基线的任何新增改动。"
	exit 0
fi

base="$(cat "$BASELINE")"
# 用 grep 做集合差，避免 comm 对排序/本地化的额外要求
added="$(printf '%s\n' "$now" | grep -vxF -f "$BASELINE" || true)"
gone="$(printf '%s\n' "$base" | grep -vxF -f <(printf '%s\n' "$now") || true)"

echo "=== 相对基线新增 ==="
[[ -n "$added" ]] && printf '%s\n' "$added" || echo "  （无）"

echo "=== 相对基线消失 ==="
[[ -n "$gone" ]] && printf '%s\n' "$gone" || echo "  （无）"
echo

# 红线：这些路径下出现「修改(M)」即为违规（新增 ?? 允许）
RED='^( ?M|M |MM|A ) +(src/|platforms/|msg/|cmake/|boards/px4/sitl/default\.px4board)'
if printf '%s\n' "$added" | grep -qE "$RED"; then
	echo "❌ 检测到既有源码被修改："
	printf '%s\n' "$added" | grep -E "$RED"
	exit 1
fi

echo "✅ 通过：没有修改既有源码或 default.px4board。"
echo "   （新增目录 / 新 board config / airframe 清单 +1 行 属于预期) "
