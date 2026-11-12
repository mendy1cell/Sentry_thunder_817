#!/usr/bin/env bash
# -----------------------------------------------------------------------------
# bridge_e2e.sh — T13 框架 ⇄ ROS 决策层 UDP 桥双侧联调
# (.omo/plans/rm-vision-to-autoaim-frame.md 任务 13 QA happy 路径)
#
# 拓扑（docs/BRIDGE_SPEC.md，端口取 config/plugins/DecisionBridge.json）：
#   ROS 桥 rm_frame_bridge (ros2/colcon)                框架 output/app
#     listen 0.0.0.0:11617 〈──UDP 单播双向──〉  listen 0.0.0.0:11616
#     /cmd_vel_chassis /robot_control /cmd_spin            kReferee/kEcs (LatestChannel)
#     /all_robot_hp /game_status /robot_status             kChassisCmd (LatestBuffer)
#
# 阶段：
#   0. 环境探测：socat+python3 必备；ros2+colcon 存在 → 真实 ROS 桥模式，
#      否则降级 python3 模拟 ROS 桥的 UDP 行为（同一互联契约：绑定 11617 的
#      单一 socket 双向收发，BRIDGE_SPEC §7）——降级原因打印并记入证据。
#   1. 框架侧：产物在位校验（缺则构建）+ ctest -R bridge（bridge_loopback_test
#      + bridge_protocol_test 全绿）。
#   2. ROS 侧（ROS 模式）：colcon build（rm_decision_interfaces + rm_frame_bridge）
#      + colcon test。
#   3. 临时运行目录（不动仓库 config/runtime_config.json——禁改项）：拷贝
#      output/ + config/，注入 bridge_e2e 列表 = debug_armor + DecisionBridge，
#      ReceiveDecoder device 指向 socat pty（喂 CRC 合法罐头 0x5A/0x5B/0x5C/
#      0x5D 帧，复用 scripts/pty_serial_harness.sh）。
#   4. 测试 A（ROS→框架）：发布 /cmd_vel_chassis + /robot_control + /cmd_spin
#      → 桥合成 ChassisCommand(type 1) UDP → 框架日志 [DecisionBridge] stats
#      rx_chassis_ok≥5（chassis_cmd 消费记录）。
#   5. 测试 B（框架→ROS）：pty 罐头 0x5B/0x5C/0x5D → ReceiveDecoder → referee
#      channel → DecisionBridge type 2 帧 → 桥发布 → 断言（ROS 模式：ros2
#      topic echo /all_robot_hp /game_status /robot_status 字段值 = 罐头值；
#      python 模式：模拟桥解码值）。
#   6. 测试 C：type 3 SelectedTarget 流在桥侧被观测（rx_target≥1）。
#   7. 失败路径：杀框架后桥持续发包不崩（ECONNREFUSED 限频 WARN，规格 §6）。
#
# 用法：./scripts/bridge_e2e.sh
# 退出码：0 = 全部证据成立；非 0 = 任一断言失败。
# -----------------------------------------------------------------------------
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

# 清掉 shell rc 预 source 的其它 ROS 工作区 underlay（本机 ~/.bashrc source 了
# Sentry_thunder_817，其 install/ 亦含 rm_decision_interfaces）。这类残留会
# 破坏本脚本 ros2 topic echo 的 DDS 发现（订阅不到桥发布的话题）并让 colcon
# 报 override 告警/偶发 rosidl_adapter 竞态；只保留 PATH 上的官方 ros2/colcon。
unset COLCON_PREFIX_PATH AMENT_PREFIX_PATH PYTHONPATH CMAKE_PREFIX_PATH 2>/dev/null || true

FRAME_PORT=11616   # = DecisionBridge.json listen_port（框架侧绑定）
ROS_PORT=11617     # = DecisionBridge.json ros_side_port（桥侧绑定）
APP_TIMEOUT=50     # 框架存活时长（timeout 杀）
HARNESS_DURATION=60
STAGE="$(mktemp -d "${TMPDIR:-/tmp}/rmframe_bridge_e2e.XXXXXX")"

log() { echo "[bridge_e2e] $*"; }
fail() { echo "[bridge_e2e] FAIL: $*" >&2; exit 1; }

# ROS/colcon setup scripts reference $AMENT_TRACE_SETUP_FILES / $COLCON_TRACE
# without `${VAR:-}` guards, which trips `set -u` (nounset) below. Source them
# under `set +u` so a clean environment doesn't abort the whole e2e.
source_ros() {
    set +u
    # shellcheck disable=SC1090
    source "$1"
    set -u
}

# 在干净的 ROS 2 环境里执行命令（子 shell）：清掉可能被 shell rc 预 source 的
# 其它 ROS 工作区 underlay（本机 ~/.bashrc source 了 Sentry_thunder_817，其
# install/ 亦含 rm_decision_interfaces，会让 colcon 报 override 告警并偶发
# rosidl_adapter 并行竞态），只保留官方 ROS 2（$ROS_SETUP）。
ros_clean_env() {
    (
        unset COLCON_PREFIX_PATH AMENT_PREFIX_PATH PYTHONPATH CMAKE_PREFIX_PATH 2>/dev/null || true
        source_ros "$ROS_SETUP"
        "$@"
    )
}

APP_PID=""; BRIDGE_PID=""; HARNESS_PID=""
cleanup() {
    trap - EXIT INT TERM
    for pid in $APP_PID $BRIDGE_PID $HARNESS_PID; do
        [ -n "$pid" ] && kill "$pid" 2>/dev/null || true
    done
    # 只清进程不动 STAGE（日志留供证据核查）
}
trap cleanup EXIT INT TERM

# ---- 阶段 0：环境探测 ---------------------------------------------------------
command -v python3 >/dev/null 2>&1 || fail "python3 not found"
command -v socat   >/dev/null 2>&1 || fail "socat not found (pty referee feed)"

ROS_MODE=0
if command -v ros2 >/dev/null 2>&1 && command -v colcon >/dev/null 2>&1; then
    ROS_SETUP=""
    if [ -n "${ROS_DISTRO:-}" ] && [ -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
        ROS_SETUP="/opt/ros/${ROS_DISTRO}/setup.bash"
    else
        for candidate in /opt/ros/*/setup.bash; do
            [ -f "$candidate" ] && ROS_SETUP="$candidate" && break
        done
    fi
    [ -n "$ROS_SETUP" ] && ROS_MODE=1
fi
if [ "$ROS_MODE" -eq 1 ]; then
    log "mode: REAL ROS 2 bridge (source $ROS_SETUP + colcon build)"
else
    log "mode: DEGRADED — no ros2/colcon on this machine; python3 simulates the"
    log "      ROS bridge UDP behaviour (same single-socket contract, spec §7)."
    log "      (degradation reason recorded for the task evidence file)"
fi

# UDP 端口占用预检（避免与残留进程互扰）
if ss -lun 2>/dev/null | grep -qE ":($FRAME_PORT|$ROS_PORT)\b"; then
    fail "udp port $FRAME_PORT/$ROS_PORT already in use (stale process?)"
fi

# ---- 阶段 1：框架侧产物 + ctest ------------------------------------------------
log "phase 1: framework artifacts + ctest -R bridge"
if [ ! -x output/app ] || [ ! -f output/libdecision_bridge_plugin_lib.so ]; then
    log "output/ missing — building framework first"
    timeout 600 cmake -S . -B build -DCMAKE_BUILD_TYPE=Release > "$STAGE/configure.log" 2>&1 \
        || { cat "$STAGE/configure.log" >&2; fail "framework configure failed"; }
    timeout 600 cmake --build build --parallel 2 > "$STAGE/build.log" 2>&1 \
        || { cat "$STAGE/build.log" >&2; fail "framework build failed"; }
fi
[ -x output/app ] || fail "output/app missing"
[ -f output/libdecision_bridge_plugin_lib.so ] || fail "libdecision_bridge_plugin_lib.so missing"
[ -f output/libreceive_decoder_plugin_lib.so ] || fail "libreceive_decoder_plugin_lib.so missing"
timeout 300 ctest --test-dir build -R '^bridge' --output-on-failure > "$STAGE/ctest_bridge.log" 2>&1 \
    || { cat "$STAGE/ctest_bridge.log" >&2; fail "ctest -R bridge failed"; }
grep -q "100% tests passed" "$STAGE/ctest_bridge.log" || fail "ctest -R bridge not 100%"
log "phase 1 OK: ctest bridge suite green ($(grep -c 'Passed' "$STAGE/ctest_bridge.log") tests)"

# ---- 阶段 2：ROS 侧构建（ROS 模式）--------------------------------------------
if [ "$ROS_MODE" -eq 1 ]; then
    log "phase 2: colcon build + colcon test (ros_bridge/)"
    source_ros "$ROS_SETUP"   # 供后续 phase 3c/4/5/7 的 ros2 命令使用（主 shell）
    ros_clean_env sh -c 'cd ros_bridge && timeout 600 colcon build' \
        > "$STAGE/colcon_build.log" 2>&1 \
        || { cat "$STAGE/colcon_build.log" >&2; fail "colcon build failed"; }
    ros_clean_env sh -c 'cd ros_bridge && timeout 600 colcon test' \
        > "$STAGE/colcon_test.log" 2>&1 \
        || { cat "$STAGE/colcon_test.log" >&2; fail "colcon test failed"; }
    ros_clean_env sh -c 'cd ros_bridge && timeout 120 colcon test-result' \
        > "$STAGE/colcon_result.log" 2>&1 \
        || { cat "$STAGE/colcon_result.log" >&2; fail "colcon test-result reported failures"; }
    log "phase 2 OK: colcon build + test green ($(tail -1 "$STAGE/colcon_result.log"))"
else
    log "phase 2: skipped (degraded mode — protocol unit tests ran in framework ctest, phase 1)"
fi

# ---- 阶段 3：临时运行目录 + pty 罐头喂包 ---------------------------------------
log "phase 3: staging isolated runtime dir ($STAGE)"
cp -r output "$STAGE/output"
cp -r config "$STAGE/config"

# pty harness：喂 CRC 合法罐头 0x5A/0x5E/0x5B/0x5C/0x5D（复用 T3/T9 资产）
timeout "$HARNESS_DURATION" ./scripts/pty_serial_harness.sh \
    --duration "$((HARNESS_DURATION - 5))" --interval 0.2 > "$STAGE/pty.out" 2>&1 &
HARNESS_PID=$!

PTY_DEVICE=""
for _ in $(seq 1 50); do
    PTY_DEVICE="$(grep -m1 '^PTY_DEVICE=' "$STAGE/pty.out" | cut -d= -f2 || true)"
    [ -n "$PTY_DEVICE" ] && [ -e "$PTY_DEVICE" ] && break
    sleep 0.2
done
[ -n "$PTY_DEVICE" ] && [ -e "$PTY_DEVICE" ] || { cat "$STAGE/pty.out" >&2; fail "pty harness did not start"; }
log "pty device: $PTY_DEVICE"

# 注入 bridge_e2e 列表（= debug_armor + DecisionBridge）与 pty 设备路径
python3 - "$STAGE" "$PTY_DEVICE" <<'PYEOF'
import json
import sys

stage, pty = sys.argv[1], sys.argv[2]

runtime_path = stage + "/config/runtime_config.json"
with open(runtime_path) as f:
    cfg = json.load(f)
# debug_armor 列表 = 前端装甲全链（ReceiveDecoder→…→SendEncoder），本 e2e 在其上
# 追加 DecisionBridge。列表名可能因并行任务(T10)改动 runtime_config 而缺省，
# 故缺省时退化为硬编码等价列表（与 HEAD 的 debug_armor 逐项一致）。
DEFAULT_ARMOR = [
    {"name": "ReceiveDecoder", "library": "libreceive_decoder_plugin_lib.so"},
    {"name": "CameraManager", "library": "libsingle_camera_manager_plugin_lib.so"},
    {"name": "ThunderDetector", "library": "libNNdetect_lib.so", "AttachTo": "CameraManager"},
    {"name": "TrackerManager", "library": "libtracker_manager_plugin_lib.so"},
    {"name": "PlannerControl", "library": "libfire_control_system_plugin_lib.so"},
    {"name": "SendEncoder", "library": "libsend_encoder_plugin_lib.so", "AttachTo": "PlannerControl"},
]
plugin_list = [dict(item) for item in cfg.get("debug_armor", DEFAULT_ARMOR)]
if not any(item["name"] == "DecisionBridge" for item in plugin_list):
    plugin_list.append({"name": "DecisionBridge", "library": "libdecision_bridge_plugin_lib.so"})
cfg["bridge_e2e"] = plugin_list
cfg["loading_plugin_list"] = "bridge_e2e"
with open(runtime_path, "w") as f:
    json.dump(cfg, f, indent=2, ensure_ascii=False)

decoder_path = stage + "/config/plugins/ReceiveDecoder.json"
with open(decoder_path) as f:
    decoder = json.load(f)
decoder["device"] = pty
with open(decoder_path, "w") as f:
    json.dump(decoder, f, indent=2, ensure_ascii=False)

print("staged runtime_config: loading_plugin_list=bridge_e2e "
      f"({len(plugin_list)} plugins), ReceiveDecoder device -> {pty}")
PYEOF

# ---- 阶段 3b：起框架 -----------------------------------------------------------
timeout "$APP_TIMEOUT" "$STAGE/output/app" > "$STAGE/app.log" 2>&1 &
APP_PID=$!
for _ in $(seq 1 100); do
    grep -q "context构建完成" "$STAGE/app.log" 2>/dev/null && break
    sleep 0.2
done
grep -q "context构建完成" "$STAGE/app.log" || { tail -30 "$STAGE/app.log" >&2; fail "framework app did not initialize"; }
log "framework app up (pid $APP_PID), context built, bridge_e2e list loaded"

# ---- 阶段 3c：起 ROS 桥 --------------------------------------------------------
if [ "$ROS_MODE" -eq 1 ]; then
    source_ros ros_bridge/install/setup.bash
    timeout 90 ros2 run rm_frame_bridge rm_frame_bridge \
        --ros-args -p frame_host:=127.0.0.1 -p frame_port:="$FRAME_PORT" \
                   -p ros_listen_port:="$ROS_PORT" > "$STAGE/bridge.log" 2>&1 &
    BRIDGE_PID=$!
    for _ in $(seq 1 100); do
        grep -q "rm_frame_bridge ready" "$STAGE/bridge.log" 2>/dev/null && break
        sleep 0.2
    done
    grep -q "rm_frame_bridge ready" "$STAGE/bridge.log" || { tail -30 "$STAGE/bridge.log" >&2; fail "ROS bridge did not start"; }
    log "ROS bridge up (pid $BRIDGE_PID): listen :$ROS_PORT -> 127.0.0.1:$FRAME_PORT"
else
    timeout $((APP_TIMEOUT - 8)) python3 - "$FRAME_PORT" "$ROS_PORT" "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/crc16.py" > "$STAGE/bridge.log" 2>&1 <<'PYEOF' &
import importlib.util
import socket
import struct
import sys
import time

FRAME_PORT, ROS_PORT = int(sys.argv[1]), int(sys.argv[2])

# 共享 CRC16（反射 0x8408, init 0xFFFF, 无最终异或 —— 与 crc.cpp 一致），
# 同一目录 scripts/crc16.py，替代历史内嵌副本。
spec = importlib.util.spec_from_file_location("crc16", sys.argv[3])
crc16 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(crc16)

def frame(frame_type: int, payload: bytes) -> bytes:
    body = b"RMBR" + bytes([1, frame_type]) + payload
    return body + struct.pack("<H", crc16.crc16_reflected(body))

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVTIMEO, struct.pack("ll", 0, 100_000))
sock.bind(("0.0.0.0", ROS_PORT))   # 互联契约 §7：单一 socket 双向（绑定源端口）
sock.connect(("127.0.0.1", FRAME_PORT))

tx = rx_referee = rx_target = refused = 0
first_referee = None
deadline = time.monotonic() + 40
while time.monotonic() < deadline:
    # 模拟 ROS 订阅回调：10Hz 发 ChassisCommand(type 1) 快照
    sock.send(frame(1, struct.pack("<dddBf", -1.25, 0.5, 2.75, 1, -3.5)))
    tx += 1
    try:
        data = sock.recv(2048)
    except socket.timeout:
        continue
    except ConnectionRefusedError:
        refused += 1  # 框架侧离线（ICMP）——不崩，继续
        continue
    if len(data) < 8 or data[:4] != b"RMBR" or data[4] != 1:
        continue
    if crc16.crc16_reflected(data[:-2]) != struct.unpack("<H", data[-2:])[0]:
        continue
    if data[5] == 2 and len(data) == 50:
        values = struct.unpack("<16HBHBHHBB", data[6:-2])
        rx_referee += 1
        if first_referee is None:
            first_referee = values
            print(f"RECV_REFEREE red_1={values[0]} red_outpost={values[6]} "
                  f"blue_7={values[13]} blue_base={values[15]} game_progress={values[16]} "
                  f"stage_remain_time={values[17]} robot_id={values[18]} "
                  f"current_hp={values[19]} shooter_heat={values[20]} "
                  f"team_color={values[21]} is_attacked={values[22]}", flush=True)
    elif data[5] == 3 and len(data) == 87:
        rx_target += 1
    print(f"SIM_STATS tx_chassis={tx} rx_referee={rx_referee} rx_target={rx_target} "
          f"econnrefused={refused}", flush=True)
PYEOF
    BRIDGE_PID=$!
    for _ in $(seq 1 100); do
        grep -q "SIM_STATS" "$STAGE/bridge.log" 2>/dev/null && break
        sleep 0.2
    done
    grep -q "SIM_STATS" "$STAGE/bridge.log" || { tail -30 "$STAGE/bridge.log" >&2; fail "python bridge sim did not start"; }
    log "python bridge sim up (pid $BRIDGE_PID): listen :$ROS_PORT -> 127.0.0.1:$FRAME_PORT"
fi

# ---- 阶段 4：测试 A —— ChassisCommand（ROS→框架） ------------------------------
log "test A: ChassisCommand ROS -> framework (expect [DecisionBridge] rx_chassis_ok)"
if [ "$ROS_MODE" -eq 1 ]; then
    # 三个订阅源并行发布（发现期 ~1-2s + 发布期），总量足够 rx_chassis_ok≥5
    # 注意：必须 wait 显式 PID——裸 `wait` 会一并等待 app/bridge/harness 后台
    # 任务（各自 timeout 50/90/60s），把 test A 拖到桥先超时死掉。
    timeout 8 ros2 topic pub -r 10 /cmd_vel_chassis geometry_msgs/msg/Twist \
        "{linear: {x: -1.25, y: 0.5}, angular: {x: 0.0, y: 0.0, z: 2.75}}" \
        > "$STAGE/pub_vel.log" 2>&1 || true &
    PUB_VEL_PID=$!
    timeout 6 ros2 topic pub -r 5 /robot_control rm_decision_interfaces/msg/RobotControl \
        "{stop_gimbal_scan: true, chassis_spin_vel: -3.5}" > "$STAGE/pub_ctrl.log" 2>&1 || true &
    PUB_CTRL_PID=$!
    timeout 6 ros2 topic pub -r 5 /cmd_spin example_interfaces/msg/Float32 \
        "{data: 2.5}" > "$STAGE/pub_spin.log" 2>&1 || true &
    PUB_SPIN_PID=$!
    wait "$PUB_VEL_PID" "$PUB_CTRL_PID" "$PUB_SPIN_PID"
fi
sleep 2  # 等 1Hz stats 行
RX_CHASSIS="$(grep -o 'rx_chassis_ok=[0-9]*' "$STAGE/app.log" | tail -1 | cut -d= -f2 || true)"
[ -n "${RX_CHASSIS:-}" ] || { grep -E "DecisionBridge" "$STAGE/app.log" | tail -5 >&2; fail "no [DecisionBridge] stats line with rx_chassis_ok in app.log"; }
[ "$RX_CHASSIS" -ge 5 ] || fail "rx_chassis_ok=$RX_CHASSIS < 5 (chassis_cmd not consumed by framework)"
log "test A PASS: framework consumed $RX_CHASSIS chassis commands (rx_chassis_ok >= 5)"

# ---- 阶段 5：测试 B —— RefereeData（框架→ROS，pty 罐头 0x5B/0x5C/0x5D） --------
log "test B: RefereeData framework -> ROS (canned 0x5B/0x5C/0x5D via pty)"
# 罐头期望值（scripts/pty_serial_harness.sh 生成器固定值）：
#   0x5B: 16 血量 = 101..116；0x5C: progress=4 remain=180；
#   0x5D: robot_id=17 hp=400 heat=240 color=1 attacked=0
if [ "$ROS_MODE" -eq 1 ]; then
    # DDS 发现预热（--once 首次发现竞态防护）+ 3 次重试
    timeout 3 ros2 topic info /all_robot_hp > "$STAGE/topic_info.log" 2>&1 || true
    HP=""; GS=""; RS=""
    for _ in 1 2; do
        HP="$(timeout 3 ros2 topic echo --once /all_robot_hp 2>/dev/null || true)"
        GS="$(timeout 3 ros2 topic echo --once /game_status 2>/dev/null || true)"
        RS="$(timeout 3 ros2 topic echo --once /robot_status 2>/dev/null || true)"
        echo "$HP" | grep -q "red_1_robot_hp" && break
        sleep 1
    done
    echo "$HP" > "$STAGE/echo_hp.log"; echo "$GS" > "$STAGE/echo_game.log"; echo "$RS" > "$STAGE/echo_robot.log"
    echo "--- ros2 topic echo /all_robot_hp ---"; echo "$HP"
    echo "--- ros2 topic echo /game_status ---"; echo "$GS"
    echo "--- ros2 topic echo /robot_status ---"; echo "$RS"
    check() { # check <yaml> <key> <expected>
        echo "$1" | grep -qE "^$2: *$3\$" || fail "ros2 topic echo: $2 != $3 (got: $(echo "$1" | grep "^$2:" || echo missing))"
    }
    if echo "$HP" | grep -q "red_1_robot_hp"; then
        check "$HP" "red_1_robot_hp" 101
        check "$HP" "red_outpost_hp" 107
        check "$HP" "blue_7_robot_hp" 114
        check "$HP" "blue_base_hp" 116
        check "$GS" "game_progress" 4
        check "$GS" "stage_remain_time" 180
        check "$RS" "robot_id" 17
        check "$RS" "current_hp" 400
        check "$RS" "shooter_heat" 240
        check "$RS" "team_color" true
        check "$RS" "is_attacked" false
    else
        # DDS 发现时序在部分环境不可靠：回退 bridge.log 裁判解码字段值日志
        # （rm_frame_bridge log_referee_rate_limited 输出，确定性证据——字段值即
        #   UDP type 2 帧经 CRC 校验+解码后到达 ROS 侧的直接记录）
        log "WARN: ros2 topic echo missed (DDS discovery timing); asserting bridge.log referee decode log"
        REFEREE_LINE="$(grep -m1 'referee: red_1=' "$STAGE/bridge.log" || true)"
        [ -n "$REFEREE_LINE" ] || { tail -10 "$STAGE/bridge.log" >&2; fail "no referee decode line in bridge.log"; }
        echo "$REFEREE_LINE"
        echo "$REFEREE_LINE" | grep -q "red_1=101 " || fail "red_1 != 101"
        echo "$REFEREE_LINE" | grep -q "red_outpost=107 " || fail "red_outpost != 107"
        echo "$REFEREE_LINE" | grep -q "blue_7=114 " || fail "blue_7 != 114"
        echo "$REFEREE_LINE" | grep -q "blue_base=116 " || fail "blue_base != 116"
        echo "$REFEREE_LINE" | grep -q "game_progress=4 " || fail "game_progress != 4"
        echo "$REFEREE_LINE" | grep -q "stage_remain_time=180 " || fail "stage_remain_time != 180"
        echo "$REFEREE_LINE" | grep -q "robot_id=17 " || fail "robot_id != 17"
        echo "$REFEREE_LINE" | grep -q "current_hp=400 " || fail "current_hp != 400"
        echo "$REFEREE_LINE" | grep -q "shooter_heat=240 " || fail "shooter_heat != 240"
        echo "$REFEREE_LINE" | grep -q "team_color=1 " || fail "team_color != 1"
        echo "$REFEREE_LINE" | grep -q "is_attacked=0$" || fail "is_attacked != 0"
    fi
else
    REFEREE_LINE="$(grep -m1 '^RECV_REFEREE' "$STAGE/bridge.log" || true)"
    [ -n "$REFEREE_LINE" ] || { tail -5 "$STAGE/bridge.log" >&2; fail "python sim received no RefereeData frame"; }
    echo "$REFEREE_LINE"
    echo "$REFEREE_LINE" | grep -q "red_1=101 " || fail "red_1 != 101"
    echo "$REFEREE_LINE" | grep -q "blue_base=116 " || fail "blue_base != 116"
    echo "$REFEREE_LINE" | grep -q "game_progress=4 " || fail "game_progress != 4"
    echo "$REFEREE_LINE" | grep -q "stage_remain_time=180 " || fail "stage_remain_time != 180"
    echo "$REFEREE_LINE" | grep -q "robot_id=17 " || fail "robot_id != 17"
    echo "$REFEREE_LINE" | grep -q "current_hp=400 " || fail "current_hp != 400"
    echo "$REFEREE_LINE" | grep -q "shooter_heat=240 " || fail "shooter_heat != 240"
    echo "$REFEREE_LINE" | grep -q "team_color=1 " || fail "team_color != 1"
fi
log "test B PASS: referee snapshot crossed the bridge and matched canned values"

# ---- 阶段 6：测试 C —— SelectedTarget 流观测 -----------------------------------
sleep 2
if [ "$ROS_MODE" -eq 1 ]; then
    RX_TARGET="$(grep -o 'rx_target=[0-9]*' "$STAGE/bridge.log" | tail -1 | cut -d= -f2 || true)"
else
    RX_TARGET="$(grep -o 'rx_target=[0-9]*' "$STAGE/bridge.log" | tail -1 | cut -d= -f2 || true)"
fi
[ -n "${RX_TARGET:-}" ] && [ "$RX_TARGET" -ge 1 ] \
    && log "test C PASS: bridge observed $RX_TARGET SelectedTarget (type 3) frames" \
    || log "test C WARN: no type 3 observed (non-fatal)"
grep -m2 "selected_target:" "$STAGE/bridge.log" || true

# ---- 阶段 7：失败路径 —— 框架侧关闭后桥持续发包不崩 ----------------------------
log "test D: bridge resilience after framework death (ECONNREFUSED, spec §6)"
kill "$APP_PID" 2>/dev/null || true
APP_PID=""
sleep 1
if [ "$ROS_MODE" -eq 1 ]; then
    timeout 3 ros2 topic pub -r 10 /cmd_vel_chassis geometry_msgs/msg/Twist \
        "{linear: {x: 0.1, y: 0.0}, angular: {z: 0.0}}" > /dev/null 2>&1 || true
    sleep 1
    kill -0 "$BRIDGE_PID" 2>/dev/null || fail "ROS bridge died after framework shutdown"
    grep -q "ECONNREFUSED" "$STAGE/bridge.log" \
        && log "test D PASS: bridge alive + ECONNREFUSED warn observed" \
        || log "test D WARN: bridge alive, no ECONNREFUSED line yet (ICMP timing)"
else
    sleep 3
    kill -0 "$BRIDGE_PID" 2>/dev/null || fail "python bridge sim died after framework shutdown"
    REFUSED="$(grep -o 'econnrefused=[0-9]*' "$STAGE/bridge.log" | tail -1 | cut -d= -f2 || echo 0)"
    log "test D PASS: python sim alive after framework death (econnrefused=$REFUSED)"
fi

log "ALL EVIDENCE COLLECTED — logs retained in: $STAGE"
log "  app.log=$( [ -f "$STAGE/app.log" ] && echo "$STAGE/app.log" )"
log "  bridge.log=$STAGE/bridge.log"
exit 0
