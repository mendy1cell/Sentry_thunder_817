// ReceiveDecoder 插件实现 —— 串口接收与冻结协议解析（T3）。
//
// 参考（行为对齐源）: /home/ben/VSG/reference/rm_vision_ws/src/rm_serial_driver/src/rm_serial_driver.cpp
//   receiveDataVision (0x5A, :272-352) / receiveDataGimbalState (0x5E, :377-404) /
//   reopenPort (:1004-1019, 1s 节奏限频重开)

#include "receive_decoder/RmReceiveDecoder.hpp"
#include "receive_decoder/mapping.hpp"

#include <memory>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "class_loader.hpp"
#include "switch_config/switch_config.hpp"
#include "time/time.hpp"
#include "type/ControlSignal.hpp"
#include "type/GimbalState.hpp"
#include "type/RefereeData.hpp"

namespace app_plugin
{
namespace
{

const char *color_name(MyColor color)
{
    return color == MyColor::Red ? "RED" : "BLUE";
}

const char *mode_name(AimMode mode)
{
    switch (mode)
    {
        case AimMode::AutoAim: return "AutoAim";
        case AimMode::SmallRune: return "SmallRune";
        case AimMode::BigRune: return "BigRune";
        case AimMode::OutPost: return "OutPost";
        case AimMode::StaticOutPost: return "StaticOutPost";
        case AimMode::BaseTop: return "BaseTop";
        case AimMode::BaseBottom: return "BaseBottom";
        default: return "Unknown";
    }
}

} // namespace

void RmReceiveDecoder::declare(app::Context &context)
{
    // 覆盖基类默认端点（合法性先例：SingleCameraManager override，见
    // src/core/app/context/README.md）——四个 LatestChannel 输出，编译期 topic
    // 常量（G1/G6：迁移链禁止空 topic / 配置驱动 topic）。
    context.declare_output_channel<ECSData>(this, plugin_topics::kEcs);
    context.declare_output_channel<ControlSignal>(this, plugin_topics::kControl);
    context.declare_output_channel<RefereeData>(this, plugin_topics::kReferee);
    context.declare_output_channel<GimbalState>(this, plugin_topics::kGimbalState);

    // 配置解析 + 校验在 declare()（主线程、线程启动前）fail-fast —— 异常干净中止启动。
    config_ = receive_decoder::load_config(receive_decoder::default_config_path());
    LOG(INFO) << "[ReceiveDecoder] config ok: device='" << config_.device
              << "' baud=" << config_.baud
              << " timestamp_offset=" << config_.timestamp_offset << " (reserved field)";

    // 裁判系统帧发布开关（部署开关，热重载 ≥1s，缺键/缺文件默认开 opt-out）。
    // 此处只读一次作启动可见性快照；运行期每帧在 handle_packet 内重新查询，不缓存。
    LOG(INFO) << "[ReceiveDecoder] referee passthrough "
              << (switch_cfg::switch_enabled("referee", "enable") ? "enabled" : "disabled");
}

void RmReceiveDecoder::process(const app::Context &context)
{
    // 整体 try/catch：任何异常不得逃出 process()（G8 #3）。
    try
    {
        // 首帧懒开：端点成员缓存 + 串口对象构造（不打开设备）。
        // Publisher 持有 channel 引用（不可重绑），须用 emplace 原地构造而非赋值。
        if (!ecs_pub_)
        {
            ecs_pub_.emplace(context.get_channel_publisher<ECSData>(this, plugin_topics::kEcs));
            control_pub_.emplace(context.get_channel_publisher<ControlSignal>(this, plugin_topics::kControl));
            referee_pub_.emplace(context.get_channel_publisher<RefereeData>(this, plugin_topics::kReferee));
            gimbal_pub_.emplace(context.get_channel_publisher<GimbalState>(this, plugin_topics::kGimbalState));
            port_ = std::make_unique<SerialPort>(config_.device, SerialPort::Direction::Read);
        }

        // 无设备 / 掉线：update() 1Hz 限频重连（reopenPort 语义），WARN 限频，
        // process() 每轮必返回（G8 #2）。
        if (!port_->is_open())
        {
            const bool opened = port_->update();
            if (!opened)
            {
                const auto now = std::chrono::steady_clock::now();
                if (now - last_open_warn_ >= std::chrono::milliseconds(900))
                {
                    LOG(WARNING) << "[ReceiveDecoder] serial device not available: "
                                 << port_->last_error() << " (retrying at ~1 Hz, device='"
                                 << config_.device << "')";
                    last_open_warn_ = now;
                }
                referee_viz_.resetSession();
                referee_viz_.tick(now, false);
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                return;
            }
            // 重连成功：丢弃重连前的半帧残留（open() 已 tcflush，这里同步解析器状态）。
            parser_.reset();
            LOG(INFO) << "[ReceiveDecoder] serial port opened: '" << config_.device
                      << "' (115200 8N1, read-only)";
        }

        // 非阻塞 read，读尽即返回（禁死循环）：read()==0 表示暂无数据。
        bool any_bytes = false;
        int n = 0;
        while ((n = port_->read(read_buf_.data(), read_buf_.size())) > 0)
        {
            any_bytes = true;
            // 收包时刻（映射表：ECSData.timestamp 与相机 InputFrame 同一时基）
            const timetool::Timestamp recv_time = timetool::now();
            for (const auto &packet : parser_.feed(read_buf_.data(), static_cast<std::size_t>(n)))
                handle_packet(packet, recv_time);
        }

        if (n < 0)
        {
            // 硬错误：SerialPort::read 已关闭 fd，下一轮起 update() 接管限频重连。
            LOG(WARNING) << "[ReceiveDecoder] serial read failed: " << port_->last_error();
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            return;
        }

        if (!any_bytes)
        {
            // 空转节流：调度线程是裸 while(true)，无数据时小睡避免 100% 空转
            //（仍满足“读尽即返回”契约——本轮已无数据可读）。
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }

        // 限频（1Hz）解码摘要：计数 + 最近字段值（可观测性 / 冒烟证据）。
        const auto now = std::chrono::steady_clock::now();
        referee_viz_.tick(now, port_->is_open());
        if (has_last_ecs_ && now - last_summary_log_ >= std::chrono::milliseconds(1000))
        {
            LOG(INFO) << "[ReceiveDecoder] rx stats: 0x5A=" << counters_.vision
                      << " 0x5E=" << counters_.gimbal << " 0x5B=" << counters_.robot_hp
                      << " 0x5C=" << counters_.game << " 0x5D=" << counters_.robot
                      << " | last ecs: detect_color=" << color_name(last_ecs_.enemy_color)
                      << " mode=" << mode_name(last_ecs_.mode)
                      << " yaw=" << last_ecs_.yaw << " pitch=" << last_ecs_.pitch
                      << " roll=" << last_ecs_.roll;
            if (has_last_gimbal_)
                LOG(INFO) << "[ReceiveDecoder] last gimbal_state: small_yaw_ready="
                          << (last_gimbal_.small_yaw_ready ? 1 : 0)
                          << " small_yaw_abs=" << last_gimbal_.small_yaw_abs
                          << " big_yaw_abs=" << last_gimbal_.big_yaw_abs
                          << " small_yaw_rel=" << last_gimbal_.small_yaw_rel;
            last_summary_log_ = now;
        }
    }
    catch (const std::exception &e)
    {
        LOG(WARNING) << "[ReceiveDecoder] exception in process() (suppressed): " << e.what();
    }
    catch (...)
    {
        LOG(WARNING) << "[ReceiveDecoder] unknown exception in process() (suppressed)";
    }
}

void RmReceiveDecoder::handle_packet(const frame_protocol::Packet &packet,
                                     timetool::Timestamp recv_time)
{
    // 裁判系统帧发布门控（部署开关，热重载 ≥1s，缺键/缺文件默认开 opt-out）：
    // 每帧到达时查询一次，关→开下一帧即恢复。仅门控 referee channel 发布，
    // 解析/CRC/字段累积照旧；0x5A/0x5E（ecs/control/gimbal_state）不受影响。
    const bool referee_passthrough = switch_cfg::switch_enabled("referee", "enable");

    std::visit(
        [this, recv_time, referee_passthrough](const auto &p) {
            using T = std::decay_t<decltype(p)>;

            if constexpr (std::is_same_v<T, frame_protocol::ReceivePacketVision>)
            {
                // 0x5A → ECSData + ControlSignal（映射表语义见 mapping.hpp）
                // 敌色合并（裁判优先）：0x5D team_color 已到则覆盖 0x5A detect_color。
                const ControlSignal signal =
                    receive_decoder::to_control_signal(p, previous_color_, referee_team_color_);
                previous_color_ = signal.detect_color;

                const ECSData ecs = receive_decoder::to_ecs_data(p, recv_time, referee_team_color_);
                last_ecs_ = ecs;
                has_last_ecs_ = true;
                counters_.vision += 1;

                if (signal.detect_color_changed)
                    LOG(INFO) << "[ReceiveDecoder] Set detect_color = " << (ecs.enemy_color == MyColor::Blue ? 1 : 0)
                              << " (" << color_name(ecs.enemy_color) << ")";
                if (!previous_rune_enable_.has_value() || *previous_rune_enable_ != signal.rune_enable)
                {
                    previous_rune_enable_ = signal.rune_enable;
                    LOG(INFO) << "[ReceiveDecoder] Rune mode "
                              << (signal.rune_enable ? "ENABLED" : "DISABLED") << " (from MCU)";
                }

                ecs_pub_->publish(std::make_shared<const ECSData>(ecs));
                control_pub_->publish(std::make_shared<const ControlSignal>(signal));
                referee_viz_.onEnemyColor(ecs.enemy_color);
            }
            else if constexpr (std::is_same_v<T, frame_protocol::ReceivePacketGimbalState>)
            {
                // 0x5E → GimbalState（后端盲跟硬门控数据源）
                const GimbalState state = receive_decoder::to_gimbal_state(p);
                last_gimbal_ = state;
                has_last_gimbal_ = true;
                counters_.gimbal += 1;
                gimbal_pub_->publish(std::make_shared<const GimbalState>(state));
            }
            else if constexpr (std::is_same_v<T, frame_protocol::ReceivePacketAllRobotHP>)
            {
                // 0x5B → RefereeData（血量字段组，其余字段组保持既有值）
                referee_accum_ = receive_decoder::apply_robot_hp(referee_accum_, p);
                counters_.robot_hp += 1;
                referee_viz_.onReferee(referee_accum_, std::chrono::steady_clock::now());
                if (referee_passthrough)
                    referee_pub_->publish(std::make_shared<const RefereeData>(referee_accum_));
            }
            else if constexpr (std::is_same_v<T, frame_protocol::ReceivePacketGameStatus>)
            {
                // 0x5C → RefereeData（比赛状态字段组）
                referee_accum_ = receive_decoder::apply_game_status(referee_accum_, p);
                counters_.game += 1;
                referee_viz_.onReferee(referee_accum_, std::chrono::steady_clock::now());
                if (referee_passthrough)
                    referee_pub_->publish(std::make_shared<const RefereeData>(referee_accum_));
            }
            else if constexpr (std::is_same_v<T, frame_protocol::ReceivePacketRobotStatus>)
            {
                // 0x5D → RefereeData（机器人状态字段组）
                referee_accum_ = receive_decoder::apply_robot_status(referee_accum_, p);
                // 敌色合并源：team_color 累积即更新，先于发布门控（不受 referee 开关门控）。
                referee_team_color_ = referee_accum_.team_color;
                counters_.robot += 1;
                referee_viz_.onReferee(referee_accum_, std::chrono::steady_clock::now());
                if (referee_passthrough)
                    referee_pub_->publish(std::make_shared<const RefereeData>(referee_accum_));
            }
        },
        packet);
}

} // namespace app_plugin

REGISTER_PLUGIN("ReceiveDecoder", app_plugin::RmReceiveDecoder)
