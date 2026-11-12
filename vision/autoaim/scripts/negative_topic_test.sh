#!/usr/bin/env bash
# -----------------------------------------------------------------------------
# negative_topic_test.sh — T9 负面 Context 测试（计划任务 9e，G21）
#
# 证明接线真实被校验（context.hpp check_io_network 的声明不兼容检查）：
#   1. 临时把 TrackerManager 的输入 topic 从 kNnFront 错接为 kImageRear
#      （sed 源常量 + 重编译 tracker 插件库——topic 是编译期常量，无法用
#      配置错接，这正是 G6 的防线；本测试从源码侧模拟"接错线"）
#   2. 临时加一套 negative_topic_test 插件列表（RearCameraManager 在
#      image_rear 上发布 InputFrame，被篡改的 TrackerManager 在同一 topic
#      上订阅 InputFrameWithNNResults → 同 topic 异类型 = 声明不兼容）
#   3. 启动 ./output/app：必须报 "[Context] declarations are incompatible"
#      且退出码非 0（且不是 124——那是超时正常存活）
#   4. 还原源码（git checkout）、重编译插件库、还原 runtime_config.json；
#      结束前断言工作区相对 HEAD 干净（本测试零残留）
#
# 用法：./scripts/negative_topic_test.sh（需要先完成过一次构建）
# 退出码：0 = 负面路径按预期失败（校验真实生效）；非 0 = 异常。
# -----------------------------------------------------------------------------
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

TRACKER_SRC=src/app_plugin/tracker_manager/src/RmTrackerManager.cpp
RUNTIME_CFG=config/runtime_config.json

log() { echo "[negative-topic-test] $*"; }
fail() { echo "[negative-topic-test] FAIL: $*" >&2; exit 1; }

# ---- 前置：tracker 源码必须相对 HEAD 干净（保证还原可靠） ---------------------
git diff --quiet HEAD -- "$TRACKER_SRC" \
    || fail "$TRACKER_SRC has uncommitted edits — refusing to tamper"
[ -f build/Makefile ] || fail "no build tree — run a build first"

cp "$RUNTIME_CFG" "$RUNTIME_CFG.t9negbak"
restore_all() {
    git checkout -- "$TRACKER_SRC" 2>/dev/null || true
    [ -f "$RUNTIME_CFG.t9negbak" ] && mv -f "$RUNTIME_CFG.t9negbak" "$RUNTIME_CFG"
}
trap restore_all EXIT INT TERM

# ---- 1. topic 错接：kNnFront → kImageRear（declare + process 端点两处） -------
sed -i 's/plugin_topics::kNnFront/plugin_topics::kImageRear/g' "$TRACKER_SRC"
grep -q "plugin_topics::kImageRear" "$TRACKER_SRC" || fail "sed tamper did not apply"
log "tampered: TrackerManager input kNnFront -> kImageRear"

# ---- 2. 负面列表：后端相机(发布 InputFrame@image_rear) + 被篡改的跟踪器 -----
python3 - <<'PYEOF'
import json

with open("config/runtime_config.json") as f:
    rc = json.load(f)
rc["loading_plugin_list"] = "negative_topic_test"
rc["negative_topic_test"] = [
    {"name": "RearCameraManager", "library": "libsingle_camera_manager_plugin_lib.so"},
    {"name": "TrackerManager", "library": "libtracker_manager_plugin_lib.so"},
]
with open("config/runtime_config.json", "w") as f:
    json.dump(rc, f, indent=4)
    f.write("\n")
PYEOF

# ---- 3. 重编译被篡改的插件库 ---------------------------------------------------
log "rebuilding tracker plugin with wrong wiring"
timeout 600 cmake --build build --parallel 2 --target tracker_manager_plugin_lib \
    > /tmp/t9_negative_build.log 2>&1 || { cat /tmp/t9_negative_build.log >&2; fail "tampered rebuild failed"; }

# ---- 4. 启动：必须声明不兼容、非 0 退出 ---------------------------------------
APP_LOG=/tmp/t9_negative_app.log
set +e
timeout 30 ./output/app > "$APP_LOG" 2>&1
APP_RC=$?
set -e
log "app exit code: $APP_RC (expect non-zero, non-124)"

[ "$APP_RC" -ne 0 ] || fail "app unexpectedly survived with exit 0"
[ "$APP_RC" -ne 124 ] || fail "app survived the full timeout (wiring was NOT rejected)"
grep -q "declarations are incompatible" "$APP_LOG" \
    || { grep -E "Context|runtime_error|what\(\)" "$APP_LOG" | head -5 >&2; \
         fail "expected '[Context] declarations are incompatible' in log"; }

log "PASS: startup rejected with 'declarations are incompatible' (exit $APP_RC)"

# ---- 5. 还原 + 零残留断言 ------------------------------------------------------
git checkout -- "$TRACKER_SRC"
mv -f "$RUNTIME_CFG.t9negbak" "$RUNTIME_CFG"
timeout 600 cmake --build build --parallel 2 --target tracker_manager_plugin_lib \
    > /tmp/t9_negative_restore_build.log 2>&1 || fail "restore rebuild failed"
git diff --quiet HEAD -- "$TRACKER_SRC" || fail "tracker source not restored"
python3 - <<'PYEOF'
import json
rc = json.load(open("config/runtime_config.json"))
assert rc["loading_plugin_list"] == "plugins", "runtime_config not restored"
assert "negative_topic_test" not in rc, "negative list leaked into runtime_config"
PYEOF
trap - EXIT INT TERM
log "restored: source, plugin lib, runtime_config (all clean vs HEAD)"
log "NEGATIVE TOPIC TEST PASSED"
exit 0
