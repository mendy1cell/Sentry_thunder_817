#include "receive_decoder/MockReceiveDecoder.hpp"
#include "receive_decoder/mapping.hpp"
#include "receive_decoder/mock_config.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>

#include "class_loader.hpp"
#include "common/paths.hpp"
#include "plugin_topics.hpp"
#include "switch_config/switch_config.hpp"
#include "time/time.hpp"

namespace app_plugin
{

namespace
{

const char *color_name(MyColor color)
{
    return color == MyColor::Red ? "Red" : "Blue";
}

} // namespace

void MockReceiveDecoder::declare(app::Context &context)
{
    // 与真 ReceiveDecoder 完全相同的四个 LatestChannel 输出（topic 台账
    // plugin_topics.hpp）——互斥装配防呆：Context 对 LatestChannel 强制
    // 至多一个生产者，同列表装配会在 check_io_network 直接抛异常中止。
    context.declare_output_channel<ECSData>(this, plugin_topics::kEcs);
    context.declare_output_channel<ControlSignal>(this, plugin_topics::kControl);
    context.declare_output_channel<RefereeData>(this, plugin_topics::kReferee);
    context.declare_output_channel<GimbalState>(this, plugin_topics::kGimbalState);

    // 配置解析 + 校验在 declare()（主线程、线程启动前）fail-fast。
    config_ = receive_decoder::load_mock_config(common::pluginConfigPath("MockReceiveDecoder.json"));
    LOG(INFO) << "[MockReceiveDecoder] loaded: rate_hz=" << config_.rate_hz
              << " team_color=" << color_name(config_.team_color)
              << " (-> enemy " << color_name(receive_decoder::opposite(config_.team_color)) << ")"
              << " rune_enable=" << (config_.rune_enable ? 1 : 0)
              << " yaw=" << config_.yaw << " pitch=" << config_.pitch
              << " roll=" << config_.roll
              << " (synthetic ECSData producer, no serial; never co-listed with ReceiveDecoder)";
}

void MockReceiveDecoder::process(const app::Context &context)
{
    // 整体 try/catch：任何异常不得逃出 process()（G8 #3）。
    try
    {
        // 端点成员懒开（Publisher 持有 channel 引用，不可重绑，须 emplace 原地构造）。
        if (!ecs_pub_)
        {
            ecs_pub_.emplace(context.get_channel_publisher<ECSData>(this, plugin_topics::kEcs));
            control_pub_.emplace(context.get_channel_publisher<ControlSignal>(this, plugin_topics::kControl));
            referee_pub_.emplace(context.get_channel_publisher<RefereeData>(this, plugin_topics::kReferee));
            gimbal_pub_.emplace(context.get_channel_publisher<GimbalState>(this, plugin_topics::kGimbalState));
        }

        // gimbal_state 只发一次静态值：后端盲跟硬门控（small_yaw_ready=true）调试用。
        if (!gimbal_state_sent_)
        {
            GimbalState gimbal;
            gimbal.small_yaw_ready = true;
            gimbal_pub_->publish(std::make_shared<const GimbalState>(gimbal));
            gimbal_state_sent_ = true;
            LOG(INFO) << "[MockReceiveDecoder] gimbal_state published once: small_yaw_ready=true";
        }

        // referee 只发一次：team_color 静态值（sim 保真——真解码器 0x5D 链路的
        // 无 C 板等价物；与真解码器同受 switches.json referee.enable 门控，
        // 关→开下一轮补发）。
        if (!referee_sent_ && switch_cfg::switch_enabled("referee", "enable"))
        {
            RefereeData referee;
            referee.team_color = config_.team_color == MyColor::Blue;
            referee_pub_->publish(std::make_shared<const RefereeData>(referee));
            referee_sent_ = true;
            LOG(INFO) << "[MockReceiveDecoder] referee published once: team_color="
                      << (referee.team_color ? 1 : 0);
        }

        // ~rate_hz 节流：未到周期先睡满余量再返回，保证低优先级线程不被饿死。
        const auto now = std::chrono::steady_clock::now();
        const auto period = std::chrono::milliseconds(1000 / std::max(1, config_.rate_hz));
        if (now - last_publish_ < period)
        {
            std::this_thread::sleep_for(period - (now - last_publish_));
            return;
        }
        last_publish_ = now;

        // 合成 ECSData：敌色 = opposite(team_color)（与真解码器裁判优先链共用
        // 同一原语——Mock 模拟"裁判已定我方色"稳态）；mode 由 rune_enable 经
        // to_aim_mode 映射（同真 ReceiveDecoder 的 0x5A rune_enable 位语义）；
        // is_start/is_ready=true，姿态取配置固定值。
        ECSData ecs;
        ecs.enemy_color = receive_decoder::opposite(config_.team_color);
        ecs.mode = receive_decoder::to_aim_mode(config_.rune_enable);
        ecs.is_start = true;
        ecs.is_ready = true;
        ecs.yaw = config_.yaw;
        ecs.pitch = config_.pitch;
        ecs.roll = config_.roll;
        ecs.timestamp = timetool::now();
        ecs_pub_->publish(std::make_shared<const ECSData>(ecs));
        ++publish_count_;

        // 限频（1Hz）摘要：可观测性 / 冒烟证据。
        if (now - last_summary_log_ >= std::chrono::seconds(1))
        {
            LOG(INFO) << "[MockReceiveDecoder] publishing ECSData: count=" << publish_count_
                      << " enemy_color=" << color_name(ecs.enemy_color)
                      << " yaw=" << ecs.yaw << " pitch=" << ecs.pitch << " roll=" << ecs.roll;
            last_summary_log_ = now;
        }
    }
    catch (const std::exception &e)
    {
        LOG(WARNING) << "[MockReceiveDecoder] exception in process() (suppressed): " << e.what();
    }
    catch (...)
    {
        LOG(WARNING) << "[MockReceiveDecoder] unknown exception in process() (suppressed)";
    }
}

} // namespace app_plugin

REGISTER_PLUGIN("MockReceiveDecoder", app_plugin::MockReceiveDecoder)
