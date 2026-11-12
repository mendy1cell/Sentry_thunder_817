#!/usr/bin/env bash
# -----------------------------------------------------------------------------
# stage_sim.sh — 生成仿真运行目录 build/sim_stage/（不修改仓库里的 config/ 和 output/）。
#
# 为什么要暂存: 框架把"配置根"定义为 可执行文件目录的上一级（main.cpp / paths.hpp），
# 仿真需要换掉 runtime_config、相机内参、再加 SimLink.json，但这些文件里有一部分
# （TrackerManager.json 等）是实车调参的现场文件，不应该被仿真覆盖。所以:
#
#   build/sim_stage/
#     output/app            <- 从 output/app 复制（让它把 stage 当作配置根）
#     output/*              <- 其余全部符号链接到真正的 output/（插件库、模型）
#     config/               <- 复制实车 config/，再叠加 src/sim_plugin/config/
#                              并把 TrackerManager/ThunderDetector 的相机内参指向 camera_info_sim.yaml
#
# 实车调参后重新运行本脚本即可同步（每次都重建 stage）。
# 用法: bash src/sim_plugin/scripts/stage_sim.sh [stage_dir]
# -----------------------------------------------------------------------------
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_ROOT="$(dirname "$SCRIPT_DIR")"            # src/sim_plugin
REPO_ROOT="$(cd "$SIM_ROOT/../.." && pwd)"
STAGE="${1:-${SIM_STAGE_DIR:-$REPO_ROOT/build/sim_stage}}"

die() { echo "stage_sim: $*" >&2; exit 1; }

[ -x "$REPO_ROOT/output/app" ] || die "output/app not found; build the project first (cmake --build build)"
[ -f "$REPO_ROOT/output/libsim_plugin_lib.so" ] || die "output/libsim_plugin_lib.so not found; build target sim_plugin_lib (needs nlohmann-json3-dev)"
[ -d "$REPO_ROOT/config/plugins" ] || die "config/plugins not found"

# 只允许在仓库的 build/ 下或显式指定的目录重建，防止误删。
case "$STAGE" in
    "$REPO_ROOT"/build/*|/tmp/*|"$HOME"/.cache/*) ;;
    *) [ "${SIM_STAGE_FORCE:-0}" = 1 ] || die "refusing to wipe '$STAGE' (outside build/ and /tmp); set SIM_STAGE_FORCE=1 to override" ;;
esac

rm -rf "$STAGE"
mkdir -p "$STAGE/output"

for entry in "$REPO_ROOT"/output/*; do
    name="$(basename "$entry")"
    [ "$name" = app ] && continue
    ln -s "$entry" "$STAGE/output/$name"
done
cp "$REPO_ROOT/output/app" "$STAGE/output/app"

cp -a "$REPO_ROOT/config" "$STAGE/config"
cp "$SIM_ROOT"/config/plugins/* "$STAGE/config/plugins/"
cp "$SIM_ROOT/config/runtime_config.json" "$STAGE/config/runtime_config.json"

# 相机内参重定向到仿真的零畸变内参。精确匹配，匹配不到就报错，避免静默用了实车内参。
for file in TrackerManager.json ThunderDetector.json; do
    target="$STAGE/config/plugins/$file"
    [ -f "$target" ] || die "$file missing from config/plugins"
    grep -q '"camera_info_path": "config/plugins/camera_info.yaml"' "$target" \
        || die "$file: expected camera_info_path line not found; update stage_sim.sh"
    sed -i 's#"camera_info_path": "config/plugins/camera_info.yaml"#"camera_info_path": "config/plugins/camera_info_sim.yaml"#' "$target"
done

echo "stage ready: $STAGE"
echo "  run:  (cd $STAGE && ./output/app)   or   bash $SCRIPT_DIR/run_autoaim.sh"
