// DecisionBridge 插件实现 —— UDP 双向桥框架侧（T12）。
//
// 协议规格: docs/BRIDGE_SPEC.md（先规格后编码；codec 单一事实来源 =
// src/app_plugin/include/bridge_protocol.hpp）。
// 收发核心（socket/限频/计数，无日志依赖）: decision_bridge/bridge_core.hpp，
// 与 tests/bridge_loopback_test.cpp 共享同一份实现。
//
// 每轮 process()（阻塞 ≤50ms，G13）：
//   1. UDP recv（SO_RCVTIMEO 50ms 只作用于第一个 recvfrom，排空非阻塞）→
//      校验 magic/version/type/长度/CRC → 合法 ChassisCommand push 到
//      kChassisCmd 单槽 buffer（latest-wins）；坏包丢弃分类计数。
//   2. 非阻塞查 referee / ecs channel 最新值 → 各自独立限频（≤50Hz）UDP
//      send 到 ROS 侧（type 2 / type 3）。
//   3. ROS 侧离线：ECONNREFUSED 计数 + 1Hz 限频 WARN，不崩溃不重连阻塞。

#include "decision_bridge/DecisionBridgePlugin.hpp"

#include <utility>

#include <glog/logging.h>

#include "class_loader.hpp"

namespace app_plugin
{

void DecisionBridgePlugin::declare(app::Context &context)
{
    // 具名 topic（plugin_topics.hpp 编译期常量，单一事实来源）：
    // referee/ecs 为 LatestChannel（多订阅者合法，与 ReceiveDecoder 并联）；
    // chassis_cmd 为 LatestBuffer（单生产者=本插件、单消费者=SendEncoder）。
    context.declare_input_channel<RefereeData>(this, plugin_topics::kReferee);
    context.declare_input_channel<ECSData>(this, plugin_topics::kEcs);
    context.declare_output_buffer<ChassisCommand>(this, plugin_topics::kChassisCmd);

    // 配置解析 + 校验在 declare()（主线程、线程启动前）fail-fast —— 异常干净中止启动。
    config_ = decision_bridge::load_config(decision_bridge::default_config_path());
    LOG(INFO) << "[DecisionBridge] config ok: listen_port=" << config_.listen_port
              << " ros_side=" << config_.ros_side_host << ":" << config_.ros_side_port
              << " min_tx_interval_ms=" << config_.min_tx_interval.count();
}

void DecisionBridgePlugin::process(const app::Context &context)
{
    // 整体 try/catch：任何异常不得逃出 process()（G8 #3）。
    try
    {
        // 首轮惰性：端点成员缓存（Publisher/Subscriber 持 channel 引用，emplace 原地构造）。
        if (!chassis_pub_)
        {
            referee_sub_.emplace(context.get_channel_subscriber<RefereeData>(this, plugin_topics::kReferee));
            ecs_sub_.emplace(context.get_channel_subscriber<ECSData>(this, plugin_topics::kEcs));
            chassis_pub_.emplace(context.get_buffer_publisher<ChassisCommand>(this, plugin_topics::kChassisCmd));
            core_ = std::make_unique<decision_bridge::BridgeCore>(config_);
        }

        // socket 非阻塞重试状态机（declare 只做语法校验，DNS/绑定在运行期探测）。
        if (!core_->socket_ok())
        {
            if (!core_->ensure_socket())
            {
                const auto now = std::chrono::steady_clock::now();
                if (now - last_socket_warn_ >= std::chrono::seconds(1))
                {
                    LOG(WARNING) << "[DecisionBridge] udp socket not available (retrying at 1Hz): "
                                 << core_->last_error();
                    last_socket_warn_ = now;
                }
                return; // process() 每轮必返回（G8 #2）
            }
            LOG(INFO) << "[DecisionBridge] udp socket ready: listen 0.0.0.0:" << config_.listen_port
                      << " → " << config_.ros_side_host << ":" << config_.ros_side_port;
        }

        // 1) RX：唯一阻塞点（≤50ms）→ kChassisCmd push（latest-wins）
        core_->recv_round(
            [this](const ChassisCommand &command)
            {
                chassis_pub_->push(command);
            });

        // 2) TX：非阻塞查 channel 新值 → 各流独立限频 ≤50Hz（latest-wins 跳帧）
        if (const auto referee = referee_sub_->try_get_new())
            core_->send_referee(*referee);

        if (const auto ecs = ecs_sub_->try_get_new())
        {
            // type 3 = ECSData 摘要 + 选择结果摘要（规格 §4）。T12 框架侧选择结果段
            // 恒零值（track buffer 单消费者槽位属 PlannerControl，桥不可再订阅；
            // 布局已冻结，ROS 侧按零值=无选择结果处理，见 docs/BRIDGE_SPEC.md §4）。
            bridge_protocol::SelectedTargetData target{};
            target.enemy_color = ecs->enemy_color == MyColor::Blue ? 1 : 0;
            target.is_start = ecs->is_start ? 1 : 0;
            target.is_ready = ecs->is_ready ? 1 : 0;
            target.yaw = ecs->yaw;
            target.pitch = ecs->pitch;
            target.roll = ecs->roll;
            target.mode = static_cast<std::uint8_t>(ecs->mode);
            core_->send_selected_target(target);
        }

        // 3) 错误观测：ECONNREFUSED 限频 WARN + 1Hz 统计汇总
        warn_if_offline();
        log_stats_if_due();
    }
    catch (const std::exception &e)
    {
        LOG(WARNING) << "[DecisionBridge] exception in process() (suppressed): " << e.what();
    }
    catch (...)
    {
        LOG(WARNING) << "[DecisionBridge] unknown exception in process() (suppressed)";
    }
}

void DecisionBridgePlugin::warn_if_offline()
{
    const auto &stats = core_->stats();
    if (stats.tx_econnrefused <= last_seen_econnrefused_)
        return;
    const auto now = std::chrono::steady_clock::now();
    if (now - last_offline_warn_ >= std::chrono::seconds(1))
    {
        LOG(WARNING) << "[DecisionBridge] ROS side offline (ECONNREFUSED, tx dropped & retried): "
                     << config_.ros_side_host << ":" << config_.ros_side_port
                     << " count=" << stats.tx_econnrefused;
        last_offline_warn_ = now;
    }
    last_seen_econnrefused_ = stats.tx_econnrefused;
}

void DecisionBridgePlugin::log_stats_if_due()
{
    const auto now = std::chrono::steady_clock::now();
    if (now - last_stats_log_ < std::chrono::seconds(1))
        return;
    last_stats_log_ = now;

    const auto &stats = core_->stats();
    LOG(INFO) << "[DecisionBridge] stats: rx_chassis_ok=" << stats.rx_chassis_ok
              << " rx_dropped=" << stats.rx_dropped_total()
              << " (magic=" << stats.rx_dropped_bad_magic
              << " version=" << stats.rx_dropped_bad_version
              << " type=" << stats.rx_dropped_bad_type
              << " length=" << stats.rx_dropped_bad_length
              << " crc=" << stats.rx_dropped_bad_crc << ")"
              << " | tx_referee=" << stats.tx_referee_frames
              << " tx_target=" << stats.tx_selected_target_frames
              << " tx_rate_skipped=" << stats.tx_skipped_rate_limited
              << " tx_errors=" << stats.tx_errors
              << " (econnrefused=" << stats.tx_econnrefused << ")";
}

} // namespace app_plugin

REGISTER_PLUGIN("DecisionBridge", app_plugin::DecisionBridgePlugin)
