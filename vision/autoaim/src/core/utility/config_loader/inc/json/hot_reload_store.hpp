#pragma once

// hot_reload_store.hpp —— ReJson 热重载配置单例的共享骨架（header-only）。
//
// switch_config（config/switches.json）与 foxglove_viz/viz_config
// （config/visualize.json）各自维护一份"进程级单例 + mutex + ReJson mtime
// 检测"热重载配置店，两份实现约 95% 相同。本头文件把相同骨架抽到两店
// 共同依赖的 config_loader（inc 导出 PUBLIC，两店均已链 config_loader_lib，
// 引 "json/hot_reload_store.hpp" 即可，无 CMake 变更、无新依赖方向）：
//   - default_config_path(filename)：/proc/self/exe → parent_path()² / "config" / filename
//   - raise_parse_error(prefix, message)：带前缀抛 std::runtime_error
//   - read_int：0/1 整数家风的类型检查 + 取值
//   - parse_modules：modules.<module>.<key> 嵌套开关表解析
//   - HotReloadStore<Derived, Config>：CRTP 骨架，持有 mutex / path / ReJson /
//     m_config / 失败标志与 refresh_if_due 主循环
//
// 两店的语义差异全部经扩展点留在各自文件：
//   - Derived 静态契约（必须提供）：
//       static std::filesystem::path default_config_path()  // 用本文件同名助手
//       static constexpr const char *log_tag()              // 如 "SwitchConfig"
//       static constexpr const char *config_label()         // 如 "switches config"
//       Config parse(const cv::FileNode &) const            // 调各自的纯解析函数
//   - 失败钩子（默认 = viz 的"只 WARNING 一次、保持可重试"策略，switch 覆写
//     为"记拒绝状态供 fail-fast 重抛"）：
//       on_file_missing()                 文件整体缺失（stat 失败）
//       on_file_unusable(reason)          文件存在但打不开/不可读
//       on_parse_failed(e)                parse 抛异常
//       on_load_success()                 parse 成功
//   - 查询语义（viz 缺键=关的 opt-in 与 switch 缺键=开的 opt-out）、dialect
//     一次性 fail-fast 缓存、windows 一次性缓存等，一律不在本骨架内。
//
// 刷新策略（持锁调用，两店一致，行为与抽骨架前逐字节相同）：
// - mtime 检测限频 ≥1s 一次；
// - 文件缺失 / 打不开 / 解析失败：从未成功加载过 → 用内置默认值；加载过 →
//   保留上一份好配置（ReJson "坏文件保留旧配置"语义）；
// - 每个失败周期只打一次 WARNING（成功加载后复位），下次 mtime 变化自动重试。

#include <chrono>
#include <ctime>
#include <exception>
#include <filesystem>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <sys/stat.h>

#include <opencv2/core/persistence.hpp>

#include "json/ReJson.hpp"

namespace hot_reload
{

/// 配置文件定位：/proc/self/exe 的 canonical 路径 →
/// parent_path().parent_path() / "config" / filename（core 层不引 app_plugin
/// 的 paths.hpp）。解析失败时退化为裸文件名——stat 将失败，走缺文件分支。
inline std::filesystem::path default_config_path(const char *filename)
{
    std::error_code error_code;
    const std::filesystem::path executable_path =
        std::filesystem::canonical("/proc/self/exe", error_code);
    if (error_code)
        return std::filesystem::path(filename);

    return executable_path.parent_path().parent_path() / "config" / filename;
}

/// 抛出带前缀（如 "[SwitchConfig] "）的解析错误。
[[noreturn]] inline void raise_parse_error(const char *prefix, const std::string &message)
{
    throw std::runtime_error(std::string(prefix) + message);
}

/// 读取整型节点；类型不符抛带前缀的错误（家风：开关用 0/1 整数，不用
/// true/false）。
inline int read_int(const cv::FileNode &node, const std::string &path, const char *prefix)
{
    if (!node.isInt())
        raise_parse_error(prefix, "'" + path + "' must be an integer (0/1)");

    int value = 0;
    node >> value;
    return value;
}

/// 解析根节点下统一的 "modules" 块：modules.<module>.<key> → 开关表。
/// 缺省（无键 / 空）返回空表。结构类型错误（非 object → object → 整数）一律
/// 抛带前缀的 std::runtime_error。require_0_1 = true 时开关值额外强制 0/1
/// （switch_config 家风）；false 时任意整数按非 0 取真（viz_config 家风）。
inline std::map<std::string, std::map<std::string, bool>> parse_modules(
    const cv::FileNode &root, const char *prefix, bool require_0_1)
{
    std::map<std::string, std::map<std::string, bool>> modules;

    const cv::FileNode modules_node = root["modules"];
    if (modules_node.empty())
        return modules;

    if (!modules_node.isMap())
        raise_parse_error(prefix, "'modules' must be a JSON object");

    for (const cv::FileNode &module_node : modules_node)
    {
        if (!module_node.isMap())
            raise_parse_error(prefix, "'modules." + module_node.name() + "' must be a JSON object");

        std::map<std::string, bool> &module_switches = modules[module_node.name()];
        for (const cv::FileNode &switch_node : module_node)
        {
            const std::string key_path =
                "modules." + module_node.name() + "." + switch_node.name();
            const int value = read_int(switch_node, key_path, prefix);
            if (require_0_1 && value != 0 && value != 1)
                raise_parse_error(
                    prefix, "'" + key_path + "' must be 0 or 1, got " + std::to_string(value));
            module_switches[switch_node.name()] = value != 0;
        }
    }

    return modules;
}

/// ReJson 热重载配置店的 CRTP 骨架。Derived 见文件头注释的静态契约与
/// 失败钩子；无虚函数、无运行时开销。持有 mutex / 路径 / ReJson 句柄 /
/// 当前配置与失败标志，Derived 经 protected 成员访问。
template <typename Derived, typename Config>
class HotReloadStore
{
public:
    /// 限频刷新（如到期）后返回当前配置快照（值拷贝，线程安全，不抛——
    /// parse 的异常已在骨架内捕获并降级）。
    Config snapshot()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        refresh_if_due();
        return m_config;
    }

protected:
    HotReloadStore() = default;

    /// mtime 限频热重载（调用方已持锁）。
    void refresh_if_due()
    {
        const auto now = std::chrono::steady_clock::now();
        if (now - m_last_check < std::chrono::seconds(1))
            return;
        m_last_check = now;

        struct stat file_state
        {
        };
        if (::stat(m_path.c_str(), &file_state) != 0)
        {
            derived().on_file_missing();
            warn_once(std::string(Derived::config_label()) + " missing: " + m_path);
            return;
        }

        const std::time_t modified_time = file_state.st_mtime;
        if (modified_time == m_last_mtime)
            return; // 文件未变化
        m_last_mtime = modified_time;

        if (!m_rejson)
        {
            // ReJson 构造即打开文件；坏 JSON 抛 cv::Exception——按各店钩子
            // 降级（viz：吞掉保持可重试；switch：记拒绝），下个 mtime 变化再试。
            try
            {
                m_rejson = std::make_unique<ReJson>(m_path);
            }
            catch (const std::exception &e)
            {
                derived().on_file_unusable(
                    std::string("failed to open ") + Derived::config_label() + ": " + e.what());
                return;
            }
            catch (...)
            {
                derived().on_file_unusable(
                    std::string("failed to open ") + Derived::config_label() + ": unknown error");
                return;
            }
        }

        // ReJson 语义：mtime 变化才重开文件；坏文件保留上一份好配置。
        m_rejson->updateJson();

        if (!m_rejson->config_.isOpened())
        {
            derived().on_file_unusable(
                std::string(Derived::config_label()) + " unreadable: " + m_path);
            return;
        }

        try
        {
            m_config = derived().parse(m_rejson->config_.root());
            m_has_good_file = true;
            m_warned = false;
            derived().on_load_success();
        }
        catch (const std::exception &e)
        {
            derived().on_parse_failed(e);
        }
    }

    /// 失败处理：每个失败周期只 WARNING 一次（成功加载后复位）。输出形如
    /// "[<log_tag>] WARNING: <reason>; keeping last good config|using built-in
    /// defaults"（无 glog 依赖，走 std::cerr）。
    void warn_once(const std::string &reason)
    {
        if (m_warned)
            return;

        m_warned = true;
        std::cerr << '[' << Derived::log_tag() << "] WARNING: " << reason
                  << (m_has_good_file ? "; keeping last good config" : "; using built-in defaults")
                  << std::endl;
    }

    Derived &derived() { return static_cast<Derived &>(*this); }

    // ---- 失败钩子默认实现（viz 语义：只 WARNING，保持可重试）----

    /// 文件整体缺失：默认无额外动作（内置默认值 / 旧配置继续生效）。
    void on_file_missing() {}

    /// 文件存在但打不开 / 不可读：默认只 WARNING 一次。
    void on_file_unusable(const std::string &reason) { warn_once(reason); }

    /// parse 抛异常：默认 WARNING 一次（"<config_label> rejected: <what>"）。
    void on_parse_failed(const std::exception &e)
    {
        warn_once(std::string(Derived::config_label()) + " rejected: " + e.what());
    }

    /// parse 成功：默认无额外动作（通用标志已在骨架内复位）。
    void on_load_success() {}

    std::mutex m_mutex;
    const std::string m_path = Derived::default_config_path().string();
    std::unique_ptr<ReJson> m_rejson;
    Config m_config;        // 内置默认值；成功加载后被覆盖
    bool m_has_good_file = false; // 是否曾成功加载过一份配置
    bool m_warned = false;        // 当前失败周期是否已 WARNING
    std::chrono::steady_clock::time_point m_last_check{};
    std::time_t m_last_mtime = 0;
};

} // namespace hot_reload
