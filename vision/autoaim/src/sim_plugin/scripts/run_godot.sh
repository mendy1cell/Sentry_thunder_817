#!/usr/bin/env bash
# 启动 rm_aim_sim（图形模式），加载与本车对齐的场景配置并打开外部自瞄控制。
#
# 仿真仓库默认位置 ~/VSG/rm_aim_sim，可用 RM_AIM_SIM_DIR 覆盖。首次使用:
#   git clone https://github.com/ForgetWW520/rm_aim_sim.git ~/VSG/rm_aim_sim
#   cd ~/VSG/rm_aim_sim && python3 tools/setup_godot.py && ./run.sh --headless --editor --import --quit
#
# 用法: bash src/sim_plugin/scripts/run_godot.sh [额外的仿真参数，例如 --quit-after-seconds=60]
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONFIG="$(cd "$SCRIPT_DIR/../config/godot" && pwd)/thunder_826.cfg"
SIM_DIR="${RM_AIM_SIM_DIR:-$HOME/VSG/rm_aim_sim}"

[ -x "$SIM_DIR/run.sh" ] || { echo "run_godot: $SIM_DIR/run.sh not found; clone rm_aim_sim or set RM_AIM_SIM_DIR" >&2; exit 1; }

cd "$SIM_DIR"
exec ./run.sh -- --remote --config="$CONFIG" "$@"
