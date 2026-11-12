#pragma once
// DecisionBridge 插件参数文件（config/plugins/DecisionBridge.json）解析与校验。
// 错误契约（G8 #1）：解析+校验在 declare() 内完成（主线程、线程启动前），
// 任何失败直接抛异常干净中止启动。纯函数实现，供插件与单测共用。
// 字段表见 docs/BRIDGE_SPEC.md §7。

#include <filesystem>
#include <stdexcept>
#include <string>

#include <opencv2/core.hpp>
#include <opencv2/core/persistence.hpp>

#include "bridge_core.hpp"
// ^ 同目录相对包含（先于 -I 路径解析）：tests 以相对路径引入本头时无
//   decision_bridge/ 的 -I，必须能自解析（对齐 bridge_core.hpp 先例）。

#include "common/paths.hpp"
// ^ 与 plugin_topics.hpp 同目录（src/app_plugin/include/），经插件 target 的
//   ../include 目录可见（零 CMake 改动）。

namespace decision_bridge
{

// 解析 + 校验。失败抛 std::runtime_error（带 [DecisionBridge] 前缀）。
// cv::FileStorage 对坏 JSON 抛 cv::Exception，统一归一为 std::runtime_error。
inline BridgeConfig load_config(const std::filesystem::path &path)
{
    cv::FileStorage storage;
    try
    {
        storage.open(path.string(), cv::FileStorage::READ);
    }
    catch (const cv::Exception &e)
    {
        throw std::runtime_error("[DecisionBridge] malformed config '" + path.string() + "': " + e.what());
    }
    if (!storage.isOpened())
        throw std::runtime_error("[DecisionBridge] failed to open config: " + path.string());

    const auto read_port = [&](const char *field) -> int
    {
        const cv::FileNode node = storage[field];
        if (node.empty() || !node.isInt())
            throw std::runtime_error(std::string("[DecisionBridge] config '") + field +
                                     "' must be an integer: " + path.string());
        return static_cast<int>(node); // cv::FileNode → int（实数写法容错）
    };

    BridgeConfig config{};
    config.listen_port = static_cast<std::uint16_t>(read_port("listen_port"));
    config.ros_side_port = static_cast<std::uint16_t>(read_port("ros_side_port"));

    const cv::FileNode host_node = storage["ros_side_host"];
    if (host_node.empty() || !host_node.isString())
        throw std::runtime_error("[DecisionBridge] config 'ros_side_host' must be a string: " + path.string());
    host_node >> config.ros_side_host;
    if (config.ros_side_host.empty())
        throw std::runtime_error("[DecisionBridge] config 'ros_side_host' must be a non-empty string");

    const cv::FileNode interval_node = storage["min_tx_interval_ms"];
    if (!interval_node.empty())
    {
        int interval = 0;
        interval_node >> interval;
        if (interval < 0 || interval > 1000)
            throw std::runtime_error("[DecisionBridge] config 'min_tx_interval_ms' must be within [0, 1000]");
        config.min_tx_interval = std::chrono::milliseconds(interval);
    }

    for (const auto [field, value] : {std::pair<const char *, int>{"listen_port", config.listen_port},
                                      {"ros_side_port", config.ros_side_port}})
    {
        if (value < 1 || value > 65535)
            throw std::runtime_error(std::string("[DecisionBridge] config '") + field +
                                     "' must be within [1, 65535], got " + std::to_string(value));
    }

    return config;
}

// 配置文件定位：统一走 common/paths.hpp（可执行文件相对；output/app → <repo>/config/）。
inline std::filesystem::path default_config_path()
{
    return common::pluginConfigPath("DecisionBridge.json");
}

} // namespace decision_bridge
