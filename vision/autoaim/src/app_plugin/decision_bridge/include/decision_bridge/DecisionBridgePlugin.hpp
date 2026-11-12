#pragma once
// DecisionBridge 插件（T12）：框架 ⇄ ROS 决策层 UDP 双向桥（框架侧）。
//
// 接线（plugin_topics.hpp 台账）：
//   input_channel<RefereeData>(kReferee)   —— ReceiveDecoder 发布（0x5B/5C/5D 累积）
//   input_channel<ECSData>(kEcs)           —— ReceiveDecoder 发布（0x5A 映射）
//   output_buffer<ChassisCommand>(kChassisCmd) —— 单生产者=本插件、单消费者=SendEncoder
//
// 阻塞契约（G13）：每轮至多一个阻塞点 = UDP recv（SO_RCVTIMEO 50ms，
// 仅第一个 recvfrom；排空非阻塞，上限 64 报/轮）。
// 错误契约（G8）：declare() 内配置解析校验 fail-fast；socket 建立/重试放
// process() 非阻塞状态机；任何异常不得逃出 process()。
// 协议: docs/BRIDGE_SPEC.md（bridge_protocol.hpp 单一事实来源）。

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "PluginBase.hpp"
#include "context.hpp"
#include "latest_buffer/latest_buffer.hpp"
#include "latest_channel/latest_channel.hpp"
#include "plugin_topics.hpp"

#include "decision_bridge/bridge_core.hpp"
#include "decision_bridge/config.hpp"

#include "type/ChassisCommand.hpp"
#include "type/ECSData.hpp"
#include "type/RefereeData.hpp"

namespace app_plugin
{

class DecisionBridgePlugin final : public app::PluginBase
{
public:
    void declare(app::Context &context) override;
    void process(const app::Context &context) override;

private:
    // ROS 侧离线（ECONNREFUSED）与 socket 打开失败的 1Hz 限频 WARN + 1Hz 统计汇总
    void warn_if_offline();
    void log_stats_if_due();

    // ---- 配置（declare() 阶段解析校验，fail-fast） ----
    decision_bridge::BridgeConfig config_{};

    // ---- 端点成员缓存（G8 #4：成员变量，禁函数级 static） ----
    // 注意：LatestChannel / LatestBuffer 模板在全局命名空间（threads_lib）。
    std::optional<::LatestChannel<RefereeData>::Subscriber> referee_sub_;
    std::optional<::LatestChannel<ECSData>::Subscriber> ecs_sub_;
    std::optional<::LatestBuffer<ChassisCommand>::Publisher> chassis_pub_;

    // ---- UDP 收发核心（首帧惰性构造） ----
    std::unique_ptr<decision_bridge::BridgeCore> core_;

    // ---- 限频日志状态（steady_clock，不受系统时间调整影响） ----
    std::chrono::steady_clock::time_point last_socket_warn_{};
    std::chrono::steady_clock::time_point last_offline_warn_{};
    std::chrono::steady_clock::time_point last_stats_log_{};
    std::uint64_t last_seen_econnrefused_ = 0; // delta 检测：新增 ECONNREFUSED 才可能 WARN
};

} // namespace app_plugin
