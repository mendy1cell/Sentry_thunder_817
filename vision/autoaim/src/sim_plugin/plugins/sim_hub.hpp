#pragma once

// 三个仿真插件共用的进程内单例: 持有唯一的 SimClient（仿真通道每个只允许一个客户端），
// 加载一次 SimLink.json，并把仿真时间映射到框架使用的 timetool::Timestamp。
//
// 三个插件编进同一个 libsim_plugin_lib.so，所以函数级 static 单例对它们是同一个对象。

#include <chrono>
#include <memory>
#include <mutex>

#include "sim_client.hpp"
#include "sim_config.hpp"
#include "time/time.hpp"

namespace sim_plugin
{

class SimHub
{
public:
    static SimHub &instance();

    // 在各插件 declare() 里调用。第一次调用解析 config/plugins/SimLink.json，之后复用；
    // 解析失败抛 std::runtime_error（启动干净中止）。
    const SimConfig &configure();

    // 返回已连接的客户端；未连接则按 1 Hz 限频尝试连接（失败返回 nullptr 并限频 WARN）。
    std::shared_ptr<link::SimClient> client();

    // 丢弃当前连接（例如状态长时间断流），下次 client() 会重新连接。
    void drop(const char *reason);

    // 把仿真时间映射成框架时间戳: ts = anchor + sim_time。
    // 好处: 暂停时时间戳不前进、仿真变慢时 dt 仍等于仿真 dt，滤波器/提前量的时间域
    // 与仿真里目标的实际运动一致。会话变化（generation 变）时重新对齐锚点。
    timetool::Timestamp toTimestamp(const link::Sample &sample);

private:
    SimHub() = default;

    std::mutex mutex_;
    bool configured_ = false;
    SimConfig config_;
    std::shared_ptr<link::SimClient> client_;
    std::chrono::steady_clock::time_point last_connect_attempt_{};
    std::chrono::steady_clock::time_point last_warn_{};

    std::uint64_t anchor_generation_ = 0;
    timetool::Timestamp anchor_{};
};

} // namespace sim_plugin
