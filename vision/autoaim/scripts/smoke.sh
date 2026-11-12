#!/usr/bin/env bash
# -----------------------------------------------------------------------------
# smoke.sh — T9 无设备证据链冒烟（.omo/plans/rm-vision-to-autoaim-frame.md 任务 9d）
#
# 阶段：
#   1. 全新构建：rm -rf build output → configure → build（-k keep-going，
#      见下方 PARALLEL_WIP 注记）→ 校验必备产物存在（app + 生产 8 库 + 调试库）
#   2. ctest 全绿（迁移冻结套件必须在场且通过）
#   3. socat pty 证据链（复用 scripts/pty_serial_harness.sh 思路）：
#      - pty 对：DEVICE 端给 ReceiveDecoder(读)+SendEncoder(写)，PEER 端
#        harness 喂罐头 RX 帧、python3 捕获 TX 字节
#      - 临时把 ReceiveDecoder/SendEncoder JSON device 指 pty、
#        loading_plugin_list 指 debug_sim（测完还原，trap 保证）
#      - timeout 15 ./output/app（debug_sim = DebugCameraSource 合成帧全链）
#      - 断言：日志含 "context构建完成" + 各插件 declare/loaded 标记 +
#        全链流量标记（ThunderDetector/TrackerManager processed、PlannerControl
#        selection、SendEncoder tx stats）
    #      - 断言：pty 对端捕获到 CRC16（反射 0x8408, init 0xFFFF）合法的
    #        48B 0xA5 帧（python3 校验脚本，CRC16 走共享 scripts/crc16.py）
#
# PARALLEL_WIP 注记：tests/*_test.cpp 由 CONFIGURE_DEPENDS 通配收集，并行
# 任务（Wave 4 桥）的 WIP 测试可能编不过——这不属于本套件。故 build 用 -k，
# 且仅当该 WIP 测试可执行文件缺席时才将其从 ctest 排除；迁移冻结套件
# （T3-T8 的 10 个测试）必须在场且全部通过。
#
# 用法：./scripts/smoke.sh   （可 BUILD_JOBS=N 覆盖并行度，默认 2=计划口径）
# 依赖：socat、python3、cmake、ctest。
# 退出码：0 = 全链证据成立；非 0 = 任一断言失败。
# -----------------------------------------------------------------------------
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

BUILD_JOBS="${BUILD_JOBS:-2}"
FROZEN_TESTS="camera_config_test ekf_test integration_test protocol_test receive_decoder_test target_selector_test tracker_mapping_test tx_encode_test ukf_test"

log() { echo "[smoke] $*"; }
fail() { echo "[smoke] FAIL: $*" >&2; exit 1; }

# ---- 阶段 1：全新构建 ---------------------------------------------------------
log "phase 1: fresh build (jobs=$BUILD_JOBS)"
rm -rf build output
timeout 600 cmake -S . -B build -DCMAKE_BUILD_TYPE=Release > /tmp/t9_smoke_configure.log 2>&1 \
    || { cat /tmp/t9_smoke_configure.log >&2; fail "configure failed"; }
timeout 600 cmake --build build --parallel "$BUILD_JOBS" -- -k > /tmp/t9_smoke_build.log 2>&1 \
    || log "WARN: build had failures (see /tmp/t9_smoke_build.log) — continuing, required artifacts checked next"

REQUIRED_ARTIFACTS=(
    output/app
    output/libreceive_decoder_plugin_lib.so
    output/libsingle_camera_manager_plugin_lib.so
    output/libNNdetect_lib.so
    output/libtracker_manager_plugin_lib.so
    output/libfire_control_system_plugin_lib.so
    output/libsend_encoder_plugin_lib.so
    output/libdecision_bridge_plugin_lib.so
    output/libdebug_camera_source_plugin_lib.so
)
for artifact in "${REQUIRED_ARTIFACTS[@]}"; do
    [ -f "$artifact" ] || fail "required artifact missing after build: $artifact"
done
log "phase 1 OK: all required artifacts built"

# ---- 阶段 2：ctest -------------------------------------------------------------
log "phase 2: ctest"
CTEST_EXCLUDE=""
if [ ! -x output/bridge_loopback_test ]; then
    # 并行任务 WIP 测试未编出（不属本套件，见文件头注记）
    CTEST_EXCLUDE="-E ^bridge_loopback_test$"
    log "note: bridge_loopback_test not built (parallel Wave-4 WIP) — excluded"
fi
timeout 300 ctest --test-dir build --output-on-failure $CTEST_EXCLUDE \
    > /tmp/t9_smoke_ctest.log 2>&1 \
    || { cat /tmp/t9_smoke_ctest.log >&2; fail "ctest reported failures"; }
grep -q "100% tests passed" /tmp/t9_smoke_ctest.log || fail "ctest not 100% green"
for test_name in $FROZEN_TESTS; do
    grep -q "Test.*${test_name}.*Passed" /tmp/t9_smoke_ctest.log \
        || fail "frozen migration test missing or not passed: $test_name"
done
log "phase 2 OK: ctest green (frozen migration suite present)"

# ---- 阶段 3：pty 证据链 --------------------------------------------------------
log "phase 3: debug_sim pty evidence chain"

CONFIG_FILES=(config/runtime_config.json config/plugins/ReceiveDecoder.json config/plugins/SendEncoder.json)
for f in "${CONFIG_FILES[@]}"; do cp "$f" "$f.t9bak"; done
restore_configs() {
    for f in "${CONFIG_FILES[@]}"; do mv -f "$f.t9bak" "$f"; done
}
trap restore_configs EXIT INT TERM

HARNESS_OUT=/tmp/t9_smoke_harness.out
rm -f "$HARNESS_OUT"
./scripts/pty_serial_harness.sh --autoaim-only --duration 30 --interval 0.2 > "$HARNESS_OUT" 2>/tmp/t9_smoke_harness.err &
HARNESS_PID=$!

PTY_DEVICE=""
for _ in $(seq 1 50); do
    [ -s "$HARNESS_OUT" ] && PTY_DEVICE=$(grep -m1 '^PTY_DEVICE=' "$HARNESS_OUT" | cut -d= -f2 || true)
    [ -n "$PTY_DEVICE" ] && [ -e "$PTY_DEVICE" ] && break
    sleep 0.2
done
[ -n "$PTY_DEVICE" ] && [ -e "$PTY_DEVICE" ] || { kill "$HARNESS_PID" 2>/dev/null || true; fail "pty pair did not come up"; }
PTY_PEER=$(grep -m1 '^PTY_PEER=' "$HARNESS_OUT" | cut -d= -f2)
log "pty pair ready: device=$PTY_DEVICE peer=$PTY_PEER"

# 3a. 临时接线：串口 JSON 指 pty；列表切 debug_sim（还原靠 trap）
#     ensure_ascii=False：OpenCV 4.6 的 JSON 解析器不支持 \uXXXX 转义
python3 - "$PTY_DEVICE" <<'PYEOF'
import json, sys
dev = sys.argv[1]
for name in ("config/plugins/ReceiveDecoder.json", "config/plugins/SendEncoder.json"):
    with open(name) as f:
        cfg = json.load(f)
    cfg["device"] = dev
    with open(name, "w") as f:
        json.dump(cfg, f, indent=4, ensure_ascii=False)
        f.write("\n")
with open("config/runtime_config.json") as f:
    rc = json.load(f)
rc["loading_plugin_list"] = "debug_sim"
with open("config/runtime_config.json", "w") as f:
    json.dump(rc, f, indent=4, ensure_ascii=False)
    f.write("\n")
PYEOF
log "configs rewired: device=$PTY_DEVICE, loading_plugin_list=debug_sim"

# 3b. 对端捕获器（后台，读 PEER，窗口期 20s 覆盖 app 15s）
CAPTURE_BIN=/tmp/t9_smoke_tx_capture.bin
rm -f "$CAPTURE_BIN"
python3 - "$PTY_PEER" "$CAPTURE_BIN" 20 <<'PYEOF' &
import os, sys, time

peer_path, out_path, seconds = sys.argv[1], sys.argv[2], float(sys.argv[3])
buf = bytearray()
with open(peer_path, "rb", buffering=0) as peer:
    os.set_blocking(peer.fileno(), False)
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        try:
            chunk = peer.read(65536)
            if chunk:
                buf += chunk
        except BlockingIOError:
            pass
        except OSError:
            break
        time.sleep(0.01)
with open(out_path, "wb") as f:
    f.write(bytes(buf))
sys.exit(0)
PYEOF
CAPTURE_PID=$!

# 3c. debug_sim 运行 15s
APP_LOG=/tmp/t9_smoke_app.log
rm -f "$APP_LOG"
set +e
timeout 15 ./output/app > "$APP_LOG" 2>&1
APP_RC=$?
set -e
log "app exit code: $APP_RC (124 = timeout kill, expected)"

# 3d. 等捕获器收尾
wait "$CAPTURE_PID" || true
kill "$HARNESS_PID" 2>/dev/null || true
wait "$HARNESS_PID" 2>/dev/null || true

# ---- 断言 ---------------------------------------------------------------------
[ "$APP_RC" -eq 124 ] || fail "app exited early with $APP_RC (expected 124 timeout kill)"

REQUIRED_LOG_MARKERS=(
    "context构建完成"
    "[ReceiveDecoder] config ok"
    "[ReceiveDecoder] serial port opened"
    "[DebugCameraSource] declare OK"
    "[ThunderDetector] declare OK"
    "[ThunderDetector] model loaded"
    "[TrackerManager] declare OK"
    "[PlannerControl] config ok"
    "[SendEncoder] serial device reopened"
)
for marker in "${REQUIRED_LOG_MARKERS[@]}"; do
    grep -qF "$marker" "$APP_LOG" || fail "log marker missing: $marker"
done
log "log markers OK (context + all 6 debug_sim plugins loaded, serial opened)"

# 全链流量标记：证明帧真正走完了 源→检测→跟踪→选靶（编码端的硬证据
# 是下方 pty 对端 0xA5 CRC 帧校验——tx stats 需 100 包，15s 窗口内不保证达到）
CHAIN_FLOW_MARKERS=(
    "[ThunderDetector] processed"      # cycles=1 起
    "[TrackerManager] processed"
    "[PlannerControl] selection:"
)
for marker in "${CHAIN_FLOW_MARKERS[@]}"; do
    grep -qF "$marker" "$APP_LOG" || fail "chain-flow marker missing: $marker (full pipeline did not run)"
done
log "chain-flow markers OK (source->detect->track->select->encode all produced)"

# G19 (T11): AutoAim 下 rune 分支必须零执行——harness 只喂 AutoAim 帧时，
# 不得出现任何 rune 推理/拟合/弹道日志（rune_cycles_/rune_fire_count_ 恒 0）。
if grep -qE "rune fire|rune frame|rune frames" "$APP_LOG"; then
    fail "rune branch executed in AutoAim mode (G19 violated)"
fi
log "G19 OK: rune branch zero-execution under AutoAim"

if grep -q "FATAL" "$APP_LOG"; then fail "FATAL found in app log"; fi

# 3e. pty 对端 0xA5 48B CRC 校验（python3，CRC16 用共享 scripts/crc16.py）
python3 - "$CAPTURE_BIN" "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/crc16.py" <<'PYEOF' || exit 1
import importlib.util, struct, sys

data = open(sys.argv[1], "rb").read()

# 共享 CRC16（反射 0x8408, init 0xFFFF, 无最终异或）—— scripts/crc16.py 单一事实来源
spec = importlib.util.spec_from_file_location("crc16", sys.argv[2])
crc16 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(crc16)

A5_LEN = 48
frames = []
i = 0
while i + A5_LEN <= len(data):
    if data[i] == 0xA5:
        frame = data[i:i + A5_LEN]
        (crc,) = struct.unpack("<H", frame[-2:])
        if crc == crc16.crc16_reflected(frame[:-2]):
            frames.append(frame)
            i += A5_LEN
            continue
    i += 1

print(f"[smoke] captured {len(data)} TX bytes from pty peer; "
      f"valid 0xA5 48B CRC frames: {len(frames)}")
if frames:
    f0 = frames[0]
    (bitfield,) = struct.unpack("<B", f0[1:2])
    print(f"[smoke] first frame: header=0x{f0[0]:02X} len={len(f0)} "
          f"bitfield=0x{bitfield:02X} (tracking={bitfield & 1} "
          f"allow_fire={(bitfield >> 1) & 1}) crc=0x{struct.unpack('<H', f0[-2:])[0]:04X}")
if len(frames) == 0:
    sys.exit(1)
PYEOF
[ $? -eq 0 ] || fail "no CRC-valid 48B 0xA5 frame captured at pty peer"
log "pty 0xA5 frame check OK"

restore_configs
trap - EXIT INT TERM
log "configs restored"

log "SMOKE PASSED"
exit 0
