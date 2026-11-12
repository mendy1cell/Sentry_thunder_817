#pragma once

// readRequired 单一权威（JSON 必填键解析，5 定义 → 1）。
//
// 原先各前端插件（ThunderDetector / ClassicDetector / tracker_config 等）各自手抄
// 一份同构的 readRequired 模板（fs 重载 ×4 + node 重载 ×1），错误文案各自硬编码
// 插件名。收敛到本头后，调用方通过 who 参数传入插件名（"ThunderDetector" /
// "ThunderDetector" / "ClassicDetector" / "TrackerManager"），错误消息与旧版
// 逐字符一致（实测文案均为 "missing config key"，无 "invalid"）。
// 本头与 plugin_topics.hpp 同目录（src/app_plugin/include/），经各插件 target
// 的 `../include` 或 `src/app_plugin/include` include 目录可见，零 CMake 改动。

#include <opencv2/core.hpp>
#include <stdexcept>
#include <string>
#include <string_view>

namespace common
{

// 顶层必填标量；键缺失时抛 std::runtime_error（who 标识调用插件）。
template <typename T>
[[nodiscard]] T readRequired(const cv::FileStorage & fs, const char * key, std::string_view who)
{
    const cv::FileNode node = fs[key];
    if (node.empty())
        throw std::runtime_error(std::string(who) + ": missing config key '" + key + "'");
    T value{};
    node >> value;
    return value;
}

// 映射节点内的必填标量；错误消息为 '<parent>.<key>'。
template <typename T>
[[nodiscard]] T readRequired(const cv::FileNode & node, const char * key, const char * parent,
                             std::string_view who)
{
    const cv::FileNode child = node[key];
    if (child.empty())
        throw std::runtime_error(std::string(who) + ": missing config key '" +
                                 std::string(parent) + "." + key + "'");
    T value{};
    child >> value;
    return value;
}

}  // namespace common
