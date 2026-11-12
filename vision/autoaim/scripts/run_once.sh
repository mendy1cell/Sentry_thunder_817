#!/usr/bin/env bash
# -----------------------------------------------------------------------------
# run_once.sh — 手动前台运行一次主程序（不自启，调试/试参用）
#
#   ./scripts/run_once.sh [args...]        # 等价于 cd 仓库根 && ./output/app
#
# 环境提示：
#   * 主程序是 while(true) 无退出路径，无设备时优雅降级存活；
#     调试可用 timeout 10 ./scripts/run_once.sh 观察限时行为。
#   * GLOG 日志直写 stderr 且默认含 INFO 级（无本地落盘文件）；
#     要留档用 ./scripts/run_once.sh 2>&1 | tee run.log。
#   * 若主程序已被 systemd 托管（rm-autoaim.service），本脚本手动前台跑会
#     与 systemd 实例并发抢设备/串口——调试前先 systemctl stop rm-autoaim。
# -----------------------------------------------------------------------------
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
cd "$REPO_ROOT"

if [ ! -x ./output/app ]; then
    echo "[run_once] ERROR: ./output/app 不存在，请先编译（docs/STARTUP.md 首次部署）" >&2
    exit 1
fi

echo "[run_once] 前台运行 ./output/app（调试用）。Ctrl-C 结束；日志直接在终端（含 INFO 级）" >&2
exec ./output/app "$@"
