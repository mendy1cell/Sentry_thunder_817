#!/usr/bin/env bash
# -----------------------------------------------------------------------------
# use_profile.sh — 一键切换 config/runtime_config.json 的 loading_plugin_list。
#
# 用法：bash scripts/use_profile.sh <plugins|debug_armor|debug_sim|debug_no_serial|thunder_warehouse|*_thunder>
#   plugins         生产全链（真串口 + 前后相机 + 决策桥）
#   debug_armor     精简前向链（真串口 + 真前相机，无后视 / 决策桥）
#   debug_sim       合成图源全链调试（DebugCameraSource，不需相机；注意仍用真串口
#                   ReceiveDecoder 提供 ECSData，无 C 板时同样饿死）
#   debug_no_serial 无 C 板调试（真相机 + MockReceiveDecoder 合成姿态，不需串口）
#   thunder_warehouse thunde_warehouse_2025 车生产列表（前端链+真串口，无后端无桥）；
#                   需与 config/switches.json 的 dialect=warehouse 配对（见 README §7）
#   *_thunder       上面四套的同内容别名（gen1 退役后八套 profile 全部为 gen2
#                   检测器；保留 *_thunder 名以兼容既有脚本/文档/习惯）
#
# 幂等：目标 profile 已是当前值时仅打印不重写。
# 出错还原：python 修改失败时自动用备份拷贝还原原文件。
# 改完配置重启生效：sudo systemctl restart rm-autoaim 或 前台 ./output/app。
# -----------------------------------------------------------------------------
set -euo pipefail

VALID_PROFILES=(plugins debug_armor debug_sim debug_no_serial thunder_warehouse classic_smoke \
    plugins_thunder debug_armor_thunder debug_sim_thunder debug_no_serial_thunder)

usage() {
    echo "usage: bash scripts/use_profile.sh <plugins|debug_armor|debug_sim|debug_no_serial|thunder_warehouse|classic_smoke|plugins_thunder|debug_armor_thunder|debug_sim_thunder|debug_no_serial_thunder>" >&2
    exit 1
}

[ "$#" -ne 1 ] && usage
PROFILE="$1"

VALID=0
for p in "${VALID_PROFILES[@]}"; do
    [ "$p" = "$PROFILE" ] && VALID=1
done
[ "$VALID" -eq 0 ] && usage

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(dirname "$SCRIPT_DIR")"
CONFIG_PATH="$REPO_ROOT/config/runtime_config.json"

python3 - "$CONFIG_PATH" "$PROFILE" <<'PYEOF'
import json
import pathlib
import re
import shutil
import sys

config_path = pathlib.Path(sys.argv[1])
profile = sys.argv[2]

try:
    with config_path.open("r", encoding="utf-8") as f:
        content = f.read()
    data = json.loads(content)
except Exception as e:
    print("error: cannot read/parse {}: {}".format(config_path, e), file=sys.stderr)
    sys.exit(1)

if profile not in data:
    print("error: profile '{}' not present in {} (existing keys: {})".format(
        profile, config_path, ", ".join(k for k in data.keys())), file=sys.stderr)
    sys.exit(1)

current = data.get("loading_plugin_list")
if current != profile:
    pattern = re.compile(r'("loading_plugin_list"\s*:\s*)"[^"]*"')
    if not pattern.search(content):
        print("error: 'loading_plugin_list' key not found in {}".format(config_path), file=sys.stderr)
        sys.exit(1)
    backup = config_path.with_name(config_path.name + ".bak")
    shutil.copy2(config_path, backup)
    try:
        new_content = pattern.sub(lambda m: m.group(1) + json.dumps(profile), content, count=1)
        with config_path.open("w", encoding="utf-8") as f:
            f.write(new_content)
        print("loading_plugin_list: {} -> {}".format(current, profile))
    except BaseException as e:
        shutil.copy2(backup, config_path)
        print("error: update failed; original restored: {}".format(e), file=sys.stderr)
        sys.exit(1)
    finally:
        backup.unlink(missing_ok=True)
else:
    print("loading_plugin_list already = {} (idempotent, no change)".format(profile))

members = [item.get("name") for item in data.get(profile, []) if isinstance(item, dict)]
print("current members [{}] ({}): {}".format(profile, len(members), ", ".join(members)))
PYEOF
