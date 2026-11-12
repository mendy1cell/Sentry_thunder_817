#pragma once

// MockReceiveDecoder 插件：无 C 板（无串口）调试路径的 ECSData 生产者。
//
// 背景：自瞄链的 ECSData（云台姿态 yaw/pitch/roll + 敌色）生产者唯一是
// RmReceiveDecoder（真串口 0x5A）。无 C 板时程序不死（串口打开失败仅限频
// WARN 重连，见 RmReceiveDecoder.cpp），但链路饿死——没有 ECSData →
// 相机不产帧、TrackerManager/PlannerControl 无输入 → 全链无输出。
//
// MockReceiveDecoder 是绕开串口的启动路径：declare() 声明与真 ReceiveDecoder
// 完全相同的四个 LatestChannel 输出（ecs/control/referee/gimbal_state，
// topic 台账 plugin_topics.hpp），process() 以 ~100Hz 节流发布合成 ECSData
// （team_color 己方色 → 敌方色经 opposite() 推导 / mode=AutoAim /
// is_start=true / is_ready=true / yaw/pitch/roll 均可配，见
// config/plugins/MockReceiveDecoder.json 与 mock_config.hpp）、发布一次
// gimbal_state 静态值（small_yaw_ready=true，后端盲跟硬门控调试用）与一次
// referee 静态值（team_color，模拟"裁判已定我方色"稳态；同真解码器受
// switches.json referee.enable 门控）；control 声明但不发布（无消费者
// 受影响，Context 仅打"无 subscriber"警告）。
//
// 互斥装配（天然防呆）：Mock 与真 ReceiveDecoder 声明了完全相同的输出
// channel，Context::check_io_network 对 LatestChannel 强制"至多一个生产者"，
// 同一列表同时装配会在启动期直接抛 "LatestChannel can have at most one
// producer" 中止。二者绝不同列表（见 docs/STARTUP.md §5）。
//
// 错误契约（G8）：配置解析+校验在 declare()（主线程、线程启动前）
// fail-fast；process() 任何异常不得逃出（整体 try/catch）。
// 阻塞契约（G13）：无阻塞输入，纯定时节流输出。

#include <chrono>
#include <cstdint>
#include <optional>

#include <glog/logging.h>

#include "ReceiveDecoder.hpp"
#include "receive_decoder/mock_config.hpp"
#include "type/ControlSignal.hpp"
#include "type/ECSData.hpp"
#include "type/GimbalState.hpp"
#include "type/RefereeData.hpp"

namespace app_plugin
{

class MockReceiveDecoder final : public ReceiveDecoder
{
public:
    void declare(app::Context &context) override;
    void process(const app::Context &context) override;

private:
    // ---- 配置（declare() 阶段解析校验，失败抛异常 fail-fast） ----
    receive_decoder::MockReceiveDecoderConfig config_{};

    // ---- 端点成员缓存（G8 #4：多实例安全，禁止函数级 static） ----
    std::optional<LatestChannel<ECSData>::Publisher> ecs_pub_;
    std::optional<LatestChannel<ControlSignal>::Publisher> control_pub_;
    std::optional<LatestChannel<RefereeData>::Publisher> referee_pub_;
    std::optional<LatestChannel<GimbalState>::Publisher> gimbal_pub_;

    // ---- 运行态 ----
    bool gimbal_state_sent_ = false;            // gimbal_state 只发一次（静态值）
    bool referee_sent_ = false;                 // referee 只发一次（team_color 静态值）
    std::chrono::steady_clock::time_point last_publish_{};    // ~rate_hz 节流
    std::uint64_t publish_count_ = 0;           // 限频摘要日志用
    std::chrono::steady_clock::time_point last_summary_log_{}; // 1Hz 摘要节流
};

} // namespace app_plugin
