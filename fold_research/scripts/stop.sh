#!/usr/bin/env bash
#
# stop.sh —— 停掉所有仿真进程
#
# ⚠️ 每次测完必须跑：`gz sim` 在后台不会随终端关闭而退出，
#    残留的实例会和下一次启动的实例抢同名话题（机器人会在 GUI 里乱闪）。

set -uo pipefail
n=$(ps -ef | grep -E '[b]in/px4|[g]z sim' | grep -v grep | wc -l)
ps -ef | grep -E '[b]in/px4|[g]z sim' | awk '{print $2}' | xargs -r kill -9
sleep 1
left=$(ps -ef | grep -E '[b]in/px4|[g]z sim' | grep -v grep | wc -l)
echo "已停止 $n 个进程，剩余 $left 个"
