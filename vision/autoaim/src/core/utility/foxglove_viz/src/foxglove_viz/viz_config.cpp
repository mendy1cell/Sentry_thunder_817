#include "foxglove_viz/viz_config.hpp"

#include <filesystem>
#include <mutex>
#include <optional>
#include <string>

#include "json/hot_reload_store.hpp"

namespace foxglove_viz::viz
{

namespace
{

constexpr char kParsePrefix[] = "[VizConfig] ";

/// 抛出带 [VizConfig] 前缀的解析错误。
[[noreturn]] void raise_parse_error(const std::string &message)
{
    hot_reload::raise_parse_error(kParsePrefix, message);
}

/// 读取整型节点；类型不符抛错（全库开关用 0/1 整数，不用 true/false）。
int read_int(const cv::FileNode &node, const std::string &path)
{
    return hot_reload::read_int(node, path, kParsePrefix);
}

/// 读取开关节点：缺键用默认值，存在则必须是 0/1 整数。
bool parse_switch(const cv::FileNode &parent, const char *key, const std::string &path, bool default_value)
{
    const cv::FileNode node = parent[key];
    if (node.empty())
        return default_value;

    return read_int(node, path) != 0;
}

/// 进程级配置单例：hot_reload::HotReloadStore 骨架（stat→mtime→ReJson 限频
/// 热重载主循环、失败周期 WARNING 均在骨架内），失败钩子全用骨架默认实现
/// （只 WARNING 一次、保持可重试）。OpenCV 窗口开关的一次性缓存留在本店。
class VizConfigStore : public hot_reload::HotReloadStore<VizConfigStore, VizConfig>
{
public:
    static VizConfigStore &instance()
    {
        static VizConfigStore store; // C++11 起 magic static 线程安全
        return store;
    }

    /// OpenCV 窗口开关：进程内首次调用读取一次并永久缓存（窗口线程不热切换）。
    bool windows_enabled_once()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_windows_cached)
        {
            refresh_if_due();
            m_windows_cached = m_config.windows_enable;
        }
        return *m_windows_cached;
    }

    // ---- HotReloadStore 静态契约 ----

    static std::filesystem::path default_config_path()
    {
        return hot_reload::default_config_path("visualize.json");
    }

    static constexpr const char *log_tag() { return "VizConfig"; }
    static constexpr const char *config_label() { return "visualize config"; }

    VizConfig parse(const cv::FileNode &root) const { return parseVizConfig(root); }

private:
    VizConfigStore() = default;

    std::optional<bool> m_windows_cached; // 窗口开关一次性缓存
};

} // namespace

VizConfig parseVizConfig(const cv::FileNode &root)
{
    VizConfig config{};

    if (root.empty())
        return config; // 空配置 → 全默认值

    if (!root.isMap())
        raise_parse_error("config root must be a JSON object");

    config.enable = parse_switch(root, "enable", "enable", config.enable);

    const cv::FileNode windows_node = root["windows"];
    if (!windows_node.empty())
    {
        if (!windows_node.isMap())
            raise_parse_error("'windows' must be a JSON object");

        config.windows_enable = parse_switch(
            windows_node, "enable", "windows.enable", config.windows_enable);
    }

    const cv::FileNode foxglove_node = root["foxglove"];
    if (!foxglove_node.empty())
    {
        if (!foxglove_node.isMap())
            raise_parse_error("'foxglove' must be a JSON object");

        const cv::FileNode host_node = foxglove_node["host"];
        if (!host_node.empty())
        {
            if (!host_node.isString())
                raise_parse_error("'foxglove.host' must be a string");

            host_node >> config.host;
            if (config.host.empty())
                raise_parse_error("'foxglove.host' must not be empty");
        }

        const cv::FileNode port_node = foxglove_node["port"];
        if (!port_node.empty())
        {
            const int port = read_int(port_node, "foxglove.port");
            if (port < 1 || port > 65535)
                raise_parse_error(
                    "'foxglove.port' must be within [1, 65535], got " + std::to_string(port));

            config.port = static_cast<std::uint16_t>(port);
        }
    }

    // modules：可缺省（缺省 = 全关，opt-in）；存在则必须是 object → object →
    // 整数（非 0 取真，不强制 0/1）。
    config.modules = hot_reload::parse_modules(root, kParsePrefix, /*require_0_1=*/false);

    return config;
}

bool enabled()
{
    return VizConfigStore::instance().snapshot().enable;
}

bool topic_enabled(const char *module, const char *key)
{
    if (module == nullptr || key == nullptr)
        return false; // 缺键语义：查询无效输入一律关闭

    const VizConfig config = VizConfigStore::instance().snapshot();

    const auto module_it = config.modules.find(module);
    if (module_it == config.modules.end())
        return false;

    const auto key_it = module_it->second.find(key);
    return key_it != module_it->second.end() && key_it->second;
}

bool windows_enabled()
{
    return VizConfigStore::instance().windows_enabled_once();
}

std::string host()
{
    return VizConfigStore::instance().snapshot().host;
}

std::uint16_t port()
{
    return VizConfigStore::instance().snapshot().port;
}

} // namespace foxglove_viz::viz
