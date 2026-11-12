#!/usr/bin/env bash
# -----------------------------------------------------------------------------
# pty_serial_harness.sh — 可复用的 socat 虚拟串口测试 harness（T3 建立，T9 复用）
#
# 用途：为 ReceiveDecoder / SendEncoder 等串口插件提供无硬件测试环境。
#   1. socat 建立一对 pty（raw、echo=0），两端暴露为符号链接：
#        <device>          —— 被测插件读/写的一端（默认 $TMPDIR/rmframe_pty_read_<pid>）
#        <device>_peer     —— harness 喂包/收包的一端
#   2. 用 python3（无交互、内嵌脚本）生成 CRC16 合法（反射 0x8408, init 0xFFFF）
#      的罐头帧文件：0x5A×2（蓝/红+fire 反馈变体）、0x5E、0x5B、0x5C、0x5D 各 1 帧。
#   3. 每 --interval 秒向 <device>_peer 写入一份罐头文件，持续 --duration 秒。
#   4. stdout 打印键值行（调用方 grep 捕获）：
#        PTY_DEVICE=<device>
#        PTY_PEER=<device>_peer
#        FEED_FILE=<罐头帧文件>
#   5. 退出时清理 socat 进程与符号链接（trap）。
#
# 用法：
#   ./scripts/pty_serial_harness.sh [--device LINK_PATH] [--duration SEC]
#                                   [--interval SEC] [--feed-file BIN]
#   例：
#     ./scripts/pty_serial_harness.sh --duration 25 > /tmp/harness.out &
#     DEV=$(grep -m1 '^PTY_DEVICE=' /tmp/harness.out | cut -d= -f2)
#
# 依赖：socat、python3。
# -----------------------------------------------------------------------------
set -euo pipefail

DEVICE_LINK=""
DURATION=10
INTERVAL=0.2
FEED_FILE=""
AUTOAIM_ONLY=0

usage() {
    sed -n '2,30p' "$0" | sed 's/^# \{0,1\}//'
}

while [ $# -gt 0 ]; do
    case "$1" in
        --device)       DEVICE_LINK="$2"; shift 2 ;;
        --duration)     DURATION="$2";    shift 2 ;;
        --interval)     INTERVAL="$2";    shift 2 ;;
        --feed-file)    FEED_FILE="$2";   shift 2 ;;
        --autoaim-only) AUTOAIM_ONLY=1;   shift ;;
        -h|--help)      usage; exit 0 ;;
        *) echo "pty_serial_harness: unknown argument '$1'" >&2; usage >&2; exit 2 ;;
    esac
done

command -v socat   >/dev/null 2>&1 || { echo "pty_serial_harness: socat not found"   >&2; exit 3; }
command -v python3 >/dev/null 2>&1 || { echo "pty_serial_harness: python3 not found" >&2; exit 3; }

if [ -z "$DEVICE_LINK" ]; then
    DEVICE_LINK="${TMPDIR:-/tmp}/rmframe_pty_read_$$"
fi
PEER_LINK="${DEVICE_LINK}_peer"

WORKDIR="$(mktemp -d "${TMPDIR:-/tmp}/rmframe_pty_harness.XXXXXX")"
SOCAT_PID=""

cleanup() {
    trap - EXIT INT TERM
    if [ -n "$SOCAT_PID" ]; then
        kill "$SOCAT_PID" 2>/dev/null || true
        wait "$SOCAT_PID" 2>/dev/null || true
    fi
    rm -f "$DEVICE_LINK" "$PEER_LINK"
    rm -rf "$WORKDIR"
}
trap cleanup EXIT INT TERM

# ---- 1. pty 对 --------------------------------------------------------------
socat -d -d pty,raw,echo=0,link="$DEVICE_LINK" pty,raw,echo=0,link="$PEER_LINK" \
    >"$WORKDIR/socat.log" 2>&1 &
SOCAT_PID=$!

for _ in $(seq 1 50); do
    [ -e "$DEVICE_LINK" ] && [ -e "$PEER_LINK" ] && break
    sleep 0.1
done
if [ ! -e "$DEVICE_LINK" ] || [ ! -e "$PEER_LINK" ]; then
    echo "pty_serial_harness: pty links did not appear (socat log: $WORKDIR/socat.log)" >&2
    exit 4
fi

# ---- 2. 罐头帧（python3 生成 CRC 合法帧，无交互） ---------------------------
if [ -z "$FEED_FILE" ]; then
    FEED_FILE="$WORKDIR/canned_frames.bin"
    AUTOAIM_ONLY="$AUTOAIM_ONLY" python3 - "$FEED_FILE" "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/crc16.py" <<'PYEOF'
import importlib.util
import os
import struct
import sys

autoaim_only = os.environ.get('AUTOAIM_ONLY') == '1'

# 共享 CRC16（反射 0x8408, init 0xFFFF, 无最终异或 —— 与 crc.cpp 字节级一致），
# 同一目录 scripts/crc16.py，替代历史内嵌副本。
spec = importlib.util.spec_from_file_location('crc16', sys.argv[2])
crc16 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(crc16)

def frame(fmt_without_crc: str, values) -> bytes:
    body = struct.pack(fmt_without_crc, *values)
    crc = crc16.crc16_reflected(body)
    return body + struct.pack('<H', crc)  # checksum 低字节在前（Append_CRC16_Check_Sum）

out = b''
# 0x5A ×2：蓝敌方色 + auto aim；红敌方色 + reset + fire 反馈
bits_blue = (1 << 0)                       # detect_color=1
bits_red_rune = (0 << 0) | (1 << 1) | (1 << 2)  # detect_color=0, reset_tracker=1, fire=1（bit2 现为 fire 反馈，非 rune_enable）
out += frame('<BB6f', (0x5A, bits_blue, 0.12, -0.34, 1.57, 0.1, 0.2, 0.3))
if not autoaim_only:
    out += frame('<BB6f', (0x5A, bits_red_rune, -0.5, 0.25, -1.57, 0.0, 0.0, 0.0))
# 0x5E：小陀螺 yaw 就绪
out += frame('<BB5f', (0x5E, 1, 0.5, -0.25, 2.0, -3.0, 0.75))
# 0x5B：16 血量
out += frame('<B16H', (0x5B, *range(101, 117)))
# 0x5C：比赛状态
out += frame('<BBH', (0x5C, 4, 180))
# 0x5D：机器人状态
out += frame('<BBHHBB', (0x5D, 17, 400, 240, 1, 0))

with open(sys.argv[1], 'wb') as f:
    f.write(out)
print(f'generated {len(out)} bytes -> {sys.argv[1]}', file=sys.stderr)
PYEOF
fi

[ -f "$FEED_FILE" ] || { echo "pty_serial_harness: feed file not found: $FEED_FILE" >&2; exit 5; }

# ---- 3. 报告 + 定时喂包 ------------------------------------------------------
echo "PTY_DEVICE=$DEVICE_LINK"
echo "PTY_PEER=$PEER_LINK"
echo "FEED_FILE=$FEED_FILE"
echo "pty_serial_harness: feeding '$FEED_FILE' to peer every ${INTERVAL}s for ${DURATION}s" >&2

END=$(( SECONDS + DURATION ))
while [ "$SECONDS" -lt "$END" ]; do
    cat "$FEED_FILE" > "$PEER_LINK" 2>/dev/null || true
    sleep "$INTERVAL"
done
