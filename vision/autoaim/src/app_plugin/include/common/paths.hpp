#pragma once

// 插件路径解析单一权威（path resolution single source of truth）。
//
// 所有插件的"仓库根 / 插件配置文件"定位统一收敛到本头，替代原先散落在 9 个
// 站点各自手抄的 /proc/self/exe → parent → parent 写法（行为等价：仍解析到
// 仓库根）。本头与 plugin_topics.hpp 同目录（src/app_plugin/include/），经各
// 插件 target 的 `../include` 或 `${CMAKE_SOURCE_DIR}/src/app_plugin/include`
// include 目录可见（与 plugin_topics.hpp 相同的可见性先例），零 CMake 改动。
//
// 框架层 main.cpp:179 的路径解析属框架层豁免，不迁移到本头（见 main.cpp 注释）。

#include <filesystem>
#include <stdexcept>
#include <string_view>

namespace common
{

// 仓库根（可执行文件相对；output/app 或 output/<测试二进制> 运行时 → <repo>/）。
// 失败抛 std::runtime_error（ec 风格，统一淘汰裸 canonical 的 filesystem_error）。
[[nodiscard]] inline std::filesystem::path executableRoot()
{
    std::error_code ec;
    const auto exe = std::filesystem::canonical("/proc/self/exe", ec);
    if (ec)
        throw std::runtime_error("cannot resolve /proc/self/exe: " + ec.message());
    return exe.parent_path().parent_path();  // output/ 的上一级 = 仓库根
}

// 插件配置文件定位：executableRoot() / "config" / "plugins" / file_name。
// 调用方传完整文件名（含 .json 后缀，如 pluginConfigPath("ThunderDetector.json")），
// 避免隐式拼接后缀。
[[nodiscard]] inline std::filesystem::path pluginConfigPath(std::string_view file_name)
{
    return executableRoot() / "config" / "plugins" / file_name;
}

}  // namespace common
