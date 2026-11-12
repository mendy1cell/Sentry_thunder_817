#!/usr/bin/env bash
# -----------------------------------------------------------------------------
# install_autostart.sh — RM AutoAim 插件框架 systemd 自启动安装/卸载/状态脚本
#
# 用法：
#   sudo bash scripts/install_autostart.sh [install|uninstall|status] [--with-bridge]
#
#   命令（默认 install）：
#     install    写入 /etc/systemd/system/rm-autoaim.service 并 enable --now；
#                交互确认或加 --with-bridge 时同时安装 rm-bridge.service
#                （ROS 桥，仅哨兵/有 ROS 决策层时用）。
#     uninstall  disable + stop + 删除 unit 文件 + daemon-reload。
#     status     systemctl status 摘要 + is-enabled 状态。
#
#   环境变量：
#     DRYRUN=1   只打印将写入的 unit 内容与将执行的 systemctl 命令，不真正执行
#                （不读 stdin、不需要 root，用于安全验证）。
#
# 安全说明：
#   - 不硬编码仓库路径，脚本用自身位置向上解析仓库根。
#   - 仅在交互终端询问 ROS 桥；非交互（管道/DRYRUN）不加 --with-bridge 则跳过。
# -----------------------------------------------------------------------------
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
APP_BIN="$REPO_ROOT/output/app"
BRIDGE_SETUP="$REPO_ROOT/ros_bridge/install/setup.bash"

DRYRUN="${DRYRUN:-0}"
WITH_BRIDGE=0
CMD="install"

for arg in "$@"; do
    case "$arg" in
        install|uninstall|status) CMD="$arg" ;;
        --with-bridge) WITH_BRIDGE=1 ;;
        -h|--help)
            echo "用法: sudo bash scripts/install_autostart.sh [install|uninstall|status] [--with-bridge]"
            echo "  DRYRUN=1 前缀可预览 unit 内容与命令清单而不执行"
            exit 0
            ;;
        *) echo "未知参数: $arg (见 --help)" >&2; exit 1 ;;
    esac
done

log()  { echo "[autostart] $*"; }
warn() { echo "[autostart] WARN: $*" >&2; }
die()  { echo "[autostart] ERROR: $*" >&2; exit 1; }

# DRYRUN=1 时不执行，只打印将要执行的命令
run_cmd() {
    if [ "$DRYRUN" = "1" ]; then
        echo "[DRYRUN] $*"
    else
        "$@"
    fi
}

# DRYRUN=1 时不写文件，只打印将要写入的内容
write_unit() {
    local path="$1" content="$2"
    if [ "$DRYRUN" = "1" ]; then
        echo "[DRYRUN] would write $path:"
        echo "----------------------------------------"
        printf '%s\n' "$content"
        echo "----------------------------------------"
    else
        printf '%s\n' "$content" > "$path"
    fi
}

require_root() {
    if [ "$(id -u)" -ne 0 ]; then
        die "需要 root 权限，请用 sudo 运行：sudo bash $0 $*"
    fi
}

# ---------------- unit 内容 --------------------------------------------------
APP_UNIT=$(cat <<EOF
[Unit]
Description=RM AutoAim plugin framework
After=network.target

[Service]
Type=simple
WorkingDirectory=${REPO_ROOT}
ExecStartPre=/bin/sleep 2
ExecStart=${APP_BIN}
Restart=always
RestartSec=3
StandardOutput=journal
StandardError=journal

[Install]
WantedBy=multi-user.target
EOF
)

BRIDGE_UNIT=$(cat <<EOF
[Unit]
Description=RM AutoAim ROS bridge (rm_frame_bridge)
After=network.target

[Service]
Type=simple
ExecStart=/bin/bash -c 'source /opt/ros/jazzy/setup.bash && source ${REPO_ROOT}/ros_bridge/install/setup.bash && ros2 run rm_frame_bridge rm_frame_bridge --ros-args -p frame_host:=127.0.0.1'
Restart=always
RestartSec=3
StandardOutput=journal
StandardError=journal

[Install]
WantedBy=multi-user.target
EOF
)

# ---------------- 命令分发 ----------------------------------------------------
case "$CMD" in
    install)
        # 前置检查：产物存在（提示先编译）
        [ -x "$APP_BIN" ] || die "未找到 $APP_BIN，请先编译（见 docs/STARTUP.md 首次部署），或确认脚本位于仓库 scripts/ 目录"
        if [ "$DRYRUN" = "1" ]; then
            log "DRYRUN 模式：不写文件、不调 systemctl、不读 stdin"
        else
            require_root install
        fi

        # ROS 桥可用性：ros_bridge/install 不存在则跳过并提示
        BRIDGE_AVAILABLE=0
        if [ -f "$BRIDGE_SETUP" ]; then
            BRIDGE_AVAILABLE=1
        else
            warn "未找到 $BRIDGE_SETUP（ROS 桥工作空间未构建），跳过 bridge 安装；"
            warn "如需使用请在 ros_bridge/ 下 colcon build（见 ros_bridge/README.md）"
        fi

        # 是否安装 bridge：--with-bridge 显式要求；否则交互终端才询问（y/N）
        INSTALL_BRIDGE=0
        if [ "$WITH_BRIDGE" = "1" ]; then
            if [ "$BRIDGE_AVAILABLE" = "1" ]; then
                INSTALL_BRIDGE=1
            else
                warn "--with-bridge 已指定但工作空间缺失，本次跳过 rm-bridge.service"
            fi
        elif [ "$DRYRUN" = "1" ] || [ ! -t 0 ]; then
            log "非交互运行且未指定 --with-bridge：跳过 ROS 桥（哨兵/有 ROS 决策层时加 --with-bridge）"
        else
            read -r -p "安装 ROS 桥服务 rm-bridge.service？[y/N] " _ans
            case "$_ans" in
                y|Y) INSTALL_BRIDGE=1 ;;
                *)   log "跳过 rm-bridge.service" ;;
            esac
        fi

        # 主服务
        log "写入 /etc/systemd/system/rm-autoaim.service"
        write_unit /etc/systemd/system/rm-autoaim.service "$APP_UNIT"

        # 桥服务（可选）
        if [ "$INSTALL_BRIDGE" = "1" ]; then
            log "写入 /etc/systemd/system/rm-bridge.service"
            write_unit /etc/systemd/system/rm-bridge.service "$BRIDGE_UNIT"
        fi

        # 生效并开机自启
        run_cmd systemctl daemon-reload
        run_cmd systemctl enable --now rm-autoaim.service
        if [ "$INSTALL_BRIDGE" = "1" ]; then
            run_cmd systemctl enable --now rm-bridge.service
        fi
        log "完成。验证：systemctl status rm-autoaim.service；日志：journalctl -u rm-autoaim -f"
        ;;

    uninstall)
        if [ "$DRYRUN" = "1" ]; then
            log "DRYRUN 模式：不写文件、不调 systemctl"
        else
            require_root uninstall
        fi
        run_cmd systemctl disable --now rm-autoaim.service 2>/dev/null || true
        run_cmd systemctl disable --now rm-bridge.service 2>/dev/null || true
        run_cmd systemctl stop rm-autoaim.service 2>/dev/null || true
        run_cmd systemctl stop rm-bridge.service 2>/dev/null || true
        run_cmd rm -f /etc/systemd/system/rm-autoaim.service /etc/systemd/system/rm-bridge.service
        run_cmd systemctl daemon-reload
        log "卸载完成：服务已停用，unit 文件已删除"
        ;;

    status)
        for svc in rm-autoaim.service rm-bridge.service; do
            if systemctl cat "$svc" >/dev/null 2>&1; then
                echo "==== $svc ===="
                systemctl status --no-pager --full "$svc" 2>&1 || true
                echo "is-enabled: $(systemctl is-enabled "$svc" 2>/dev/null || echo 'disabled/unknown')"
            else
                echo "==== $svc ====  (未安装)"
            fi
        done
        ;;
esac
