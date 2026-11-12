#include "switch_config/switch_config.hpp"

#include <exception>
#include <filesystem>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>

#include "json/hot_reload_store.hpp"

namespace switch_cfg
{

namespace
{

constexpr char kParsePrefix[] = "[SwitchConfig] ";

/// 抛出带 [SwitchConfig] 前缀的解析错误。
[[noreturn]] void raise_parse_error(const std::string &message)
{
    hot_reload::raise_parse_error(kParsePrefix, message);
}

/// 进程级配置单例：hot_reload::HotReloadStore 骨架（stat→mtime→ReJson 限频
/// 热重载主循环、失败周期 WARNING 均在骨架内）+ switch 的"记拒绝"差异。
///
/// 与 viz 的关键差异（全部经骨架失败钩子实现）：文件存在但内容被拒
/// （dialect 缺失/未知、类型错）时记录 m_rejected + 原因——modules 查询仍
/// 走"保留上一份好配置"，但 dialect() 首次调用会 fail-fast 重抛（部署方言
/// 绝不能猜）。文件整体缺失不算被拒：清掉拒绝标记，回退 fail-open 默认值。
class SwitchConfigStore : public hot_reload::HotReloadStore<SwitchConfigStore, SwitchConfig>
{
public:
    static SwitchConfigStore &instance()
    {
        static SwitchConfigStore store; // C++11 起 magic static 线程安全
        return store;
    }

    /// 协议方言：进程内首次调用读取一次并永久缓存（不热切——运行中换
    /// 协议太危险；参照 viz windows_enabled 的一次性缓存写法）。文件整体
    /// 缺失 → 默认 Dialect::Sentry；文件存在但最近一次解析被拒 → 重抛
    /// 解析错误（[SwitchConfig] 前缀，供 declare() fail-fast 中止启动）。
    Dialect dialect_once()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_dialect_cached)
        {
            refresh_if_due();
            if (m_rejected)
                throw std::runtime_error(m_reject_reason);

            m_dialect_cached = m_config.dialect;
        }
        return *m_dialect_cached;
    }

    // ---- HotReloadStore 静态契约 ----

    static std::filesystem::path default_config_path()
    {
        return hot_reload::default_config_path("switches.json");
    }

    static constexpr const char *log_tag() { return "SwitchConfig"; }
    static constexpr const char *config_label() { return "switches config"; }

    SwitchConfig parse(const cv::FileNode &root) const { return parseSwitchConfig(root); }

    // ---- 失败钩子：switch 的"记拒绝"语义 ----

    /// 文件整体缺失 ≠ 被拒：清拒绝标记，fail-open 回退 Sentry（老车零影响）。
    void on_file_missing()
    {
        m_rejected = false;
        m_reject_reason.clear();
    }

    /// 文件存在却打不开 / 不可读 = 方言无法确认 → 记为被拒（dialect()
    /// fail-fast）；modules 查询保持上一份好配置/默认值。
    void on_file_unusable(const std::string &reason) { reject(reason); }

    /// parseSwitchConfig 的消息已带前缀，reject 内 with_prefix 不重复加。
    void on_parse_failed(const std::exception &e) { reject(e.what()); }

    /// 成功加载：清拒绝标记（dialect() 此后可正常取值）。
    void on_load_success()
    {
        m_rejected = false;
        m_reject_reason.clear();
    }

private:
    SwitchConfigStore() = default;

    /// 记录"文件存在但内容被拒"，供 dialect_once() fail-fast 重抛。
    void reject(const std::string &reason)
    {
        m_rejected = true;
        m_reject_reason = with_prefix(reason);
        warn_once(reason);
    }

    /// 统一加 [SwitchConfig] 前缀（已带前缀的消息原样返回）。
    static std::string with_prefix(const std::string &message)
    {
        if (message.rfind(kParsePrefix, 0) == 0)
            return message;
        return kParsePrefix + message;
    }

    bool m_rejected = false;                 // 文件存在但最近一次解析被拒
    std::string m_reject_reason;             // 被拒原因（带 [SwitchConfig] 前缀）
    std::optional<Dialect> m_dialect_cached; // 方言一次性缓存（不热切）
};

} // namespace

SwitchConfig parseSwitchConfig(const cv::FileNode &root)
{
    if (root.empty())
        raise_parse_error("'dialect' is required (\"sentry\"/\"warehouse\"): config file exists but is empty");
    if (!root.isMap())
        raise_parse_error("config root must be a JSON object");

    // dialect：文件存在即必填（缺键/非字符串/未知值都 fail-fast，不猜方言）。
    const cv::FileNode dialect_node = root["dialect"];
    if (dialect_node.empty())
        raise_parse_error("'dialect' is required (\"sentry\"/\"warehouse\")");
    if (!dialect_node.isString())
        raise_parse_error("'dialect' must be a string (\"sentry\"/\"warehouse\")");

    std::string dialect;
    dialect_node >> dialect;

    SwitchConfig config{};
    if (dialect == "sentry")
        config.dialect = Dialect::Sentry;
    else if (dialect == "warehouse")
        config.dialect = Dialect::Warehouse;
    else
        raise_parse_error(
            "unknown 'dialect' \"" + dialect + "\" (expected \"sentry\"/\"warehouse\")");

    // modules：可缺省（缺省 = 全部默认开，opt-out）；存在则必须是
    // object → object → 0/1 整数（0/1 家风强制）。
    config.modules = hot_reload::parse_modules(root, kParsePrefix, /*require_0_1=*/true);

    return config;
}

Dialect dialect()
{
    return SwitchConfigStore::instance().dialect_once();
}

const char *dialectName()
{
    return dialect() == Dialect::Sentry ? "sentry" : "warehouse";
}

bool switch_enabled(const char *module, const char *key)
{
    if (module == nullptr || key == nullptr)
        return true; // 缺键语义（opt-out）：查询无效输入一律默认开

    const SwitchConfig config = SwitchConfigStore::instance().snapshot();

    const auto module_it = config.modules.find(module);
    if (module_it == config.modules.end())
        return true; // 缺模块 = 默认开

    const auto key_it = module_it->second.find(key);
    if (key_it == module_it->second.end())
        return true; // 缺键 = 默认开

    return key_it->second;
}

} // namespace switch_cfg
