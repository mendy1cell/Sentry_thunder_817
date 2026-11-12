#!/usr/bin/env bash
# 暂存仿真运行目录并前台启动自瞄（需要先在另一个终端启动仿真: run_godot.sh）。
# 用法: bash src/sim_plugin/scripts/run_autoaim.sh
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
STAGE="${SIM_STAGE_DIR:-$REPO_ROOT/build/sim_stage}"

bash "$SCRIPT_DIR/stage_sim.sh" "$STAGE"
cd "$STAGE"
exec ./output/app
