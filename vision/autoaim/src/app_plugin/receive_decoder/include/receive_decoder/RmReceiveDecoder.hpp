#pragma once

// ReceiveDecoder 插件：串口接收 + 冻结协议解析（0x5A/0x5E/0x5B/0x5C/0x5D）
// → LatestChannel 发布 ECSData/ControlSignal/RefereeData/GimbalState。
//
// 错误契约（G8）：
//   - declare()：端点声明 + 配置解析校验（fail-fast，异常中止启动）；
//   - process()：串口打开走首次 process() 懒开 + SerialPort::update() 1Hz 限频重连，
//     失败只 WARN 限频；非阻塞 read 读尽即返回，任何异常不得逃出 process()。
// 阻塞契约（G13）：无阻塞输入，纯非阻塞轮询。

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>

#include <glog/logging.h>

#include "ReceiveDecoder.hpp"
#include "plugin_topics.hpp"
#include "protocol/parser.hpp"
#include "serial_port.hpp"
#include "receive_decoder/config.hpp"
#include "receive_decoder/referee_foxglove_viz.hpp"
#include "type/ControlSignal.hpp"
#include "type/ECSData.hpp"
#include "type/GimbalState.hpp"
#include "type/RefereeData.hpp"

namespace app_plugin
{

class RmReceiveDecoder final : public ReceiveDecoder
{
public:
    void declare(app::Context &context) override;
    void process(const app::Context &context) override;

private:
    void handle_packet(const frame_protocol::Packet &packet, timetool::Timestamp recv_time);

    // ---- 配置（declare() 阶段解析校验） ----
    receive_decoder::ReceiveDecoderConfig config_{};

    // ---- 端点成员缓存（G8 #4：多实例安全，禁止函数级 static） ----
    // 注意：LatestChannel 模板在全局命名空间（threads_lib），不在 app:: 内。
    std::optional<LatestChannel<ECSData>::Publisher> ecs_pub_;
    std::optional<LatestChannel<ControlSignal>::Publisher> control_pub_;
    std::optional<LatestChannel<RefereeData>::Publisher> referee_pub_;
    std::optional<LatestChannel<GimbalState>::Publisher> gimbal_pub_;

    // ---- 运行态 ----
    std::unique_ptr<SerialPort> port_;
    frame_protocol::StreamParser parser_;          // 跨 process() 调用的帧状态机
    std::optional<MyColor> previous_color_;         // detect_color 变更检测
    std::optional<bool> previous_rune_enable_;      // rune 使能变更日志用
    RefereeData referee_accum_{};                   // 0x5B/5C/5D 字段合并累积
    std::optional<bool> referee_team_color_;        // 0x5D team_color（敌色合并用，不受 referee 发布开关门控）
    bool has_last_ecs_ = false;
    ECSData last_ecs_{};                            // 限频摘要日志用
    bool has_last_gimbal_ = false;
    GimbalState last_gimbal_{};

    struct RxCounters
    {
        std::uint64_t vision = 0;  // 0x5A
        std::uint64_t gimbal = 0;  // 0x5E
        std::uint64_t robot_hp = 0; // 0x5B
        std::uint64_t game = 0;    // 0x5C
        std::uint64_t robot = 0;   // 0x5D
    } counters_;

    // 限频日志时间戳（steady_clock，不受系统时间调整影响）
    std::chrono::steady_clock::time_point last_open_warn_{};
    std::chrono::steady_clock::time_point last_summary_log_{};

    // 非阻塞 read 的单次块缓冲（读尽即返回，禁死循环）
    std::array<std::uint8_t, 512> read_buf_{};

    receive_decoder::RefereeFoxgloveViz referee_viz_;
};

} // namespace app_plugin
