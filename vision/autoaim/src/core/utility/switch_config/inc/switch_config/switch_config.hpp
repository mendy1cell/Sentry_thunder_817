#pragma once

// 部署开关（config/switches.json）——多车部署系统的配置承载组件。
//
// 每台车的部署差异集中在一个文件里：
//   dialect                  协议方言，可选 "sentry"/"warehouse"（每车 MCU
//                            固件不同，运行中不热切）。
//   modules.<module>.<key>   模块功能开关（0/1 整数，与 visualize.json 家风
//                            一致，不用 true/false）；modules 键后续按模块
//                            扩展（referee / bridge / ...）。
//
// 骨架与 viz_config（foxglove_viz）共用 hot_reload::HotReloadStore
// （config_loader/inc/json/hot_reload_store.hpp）：单例 + mutex + ReJson
// （mtime 检测）热重载，mtime 检测限频 ≥1s 一次。三处语义与 viz 刻意不同：
//   1. dialect 一次性缓存 + fail-fast：进程内首次调用读一次并永久缓存
//      （不热切——运行中换协议太危险）。文件存在但 dialect 缺失/未知值 →
//      抛 std::runtime_error（[SwitchConfig] 前缀），由插件 declare()
//      fail-fast 中止启动；文件整体缺失 → 一次 WARNING + 默认
//      Dialect::Sentry（老车零影响，fail-open 是硬要求）。
//   2. switch_enabled 缺键 = true（opt-out，默认开）：部署开关是"关掉
//      不用的"，不是"打开调试的"——与 viz 的 topic_enabled（缺键 = 关）
//      相反。缺模块/缺键/空指针输入一律返回 true。
//   3. 开关值类型错误 → 保留上一份好配置 + WARNING（ReJson 语义），
//      switch_enabled() 查询路径绝不抛异常。
//
// 线程安全：内部单例持 mutex，所有公开函数返回值拷贝，可被多插件线程
// 并发调用（dialect()/dialectName() 在文件被拒时抛异常，见上）。
//
// 配置定位：/proc/self/exe 的 canonical 路径 → parent_path().parent_path() /
// "config" / "switches.json"（与 viz_config 的 visualize.json 定位同款；
// switch_config 属 core 层，不引用 app_plugin 的 paths.hpp）。

#include <map>
#include <string>

#include <opencv2/core/persistence.hpp>

namespace switch_cfg
{

/// @brief 协议方言（每车 MCU 固件不同）。
enum class Dialect
{
    Sentry,    ///< thunder_sentry_new404 usb_task.h 方言（52B 含 dz2）。
    Warehouse, ///< thunde_warehouse_2025 Usart_task.h 方言。
};

/// @brief switches.json 的解析结果（纯数据）。
struct SwitchConfig
{
    /// 协议方言。缺省 Sentry——仅"文件整体缺失"的 fail-open 路径用到该
    /// 默认值；文件存在时 parseSwitchConfig 要求 dialect 必填。
    Dialect dialect = Dialect::Sentry;
    /// 模块开关表：module → key → 是否启用。缺模块/缺键在查询层
    /// （switch_enabled）一律视为开（opt-out）。
    std::map<std::string, std::map<std::string, bool>> modules;
};

/// @brief 纯解析函数（可单测，tests/switch_config_test.cpp）。
///
/// 文件存在（root 可用）时 'dialect' 必填，只接受精确的 "sentry"/"warehouse"
/// 字符串（大小写敏感、不做 trim）；'modules' 子结构类型错误、开关值非
/// 0/1 整数等一律抛 std::runtime_error（消息带 [SwitchConfig] 前缀）。
/// 单例包装层对 switch_enabled 路径捕获该异常并降级为 WARNING（保留
/// 上一份好配置）；dialect() 首次调用则重抛以 fail-fast 中止启动。
///
/// @param root 配置根节点（cv::FileStorage::root()）。
/// @return 解析结果。
SwitchConfig parseSwitchConfig(const cv::FileNode &root);

/// @brief 协议方言：进程内首次调用读取一次并永久缓存（不热切——运行中
/// 换协议太危险）。
///
/// 文件存在但 dialect 缺失/未知值 → 抛 std::runtime_error（[SwitchConfig]
/// 前缀），由插件 declare() fail-fast 中止启动；文件整体缺失 → 一次
/// WARNING + 默认 Dialect::Sentry（老车零影响）。
///
/// @return 当前车的协议方言。
Dialect dialect();

/// @brief 方言名字符串（"sentry"/"warehouse"），用于启动日志。
/// @return 与 dialect() 对应的小写名字（静态存储期字符串）。
const char *dialectName();

/// @brief 模块功能开关查询（热重载，mtime 检测限频 ≥1s），如
/// ("referee", "enable")。
///
/// 语义与 viz 相反：缺模块/缺键 = true（opt-out，默认开）——部署开关是
/// "关掉不用的"，不是"打开调试的"。仅接受 0/1 整数（家风）；类型错误 →
/// 保留上一份好配置 + WARNING（ReJson 语义），本函数不抛异常。
///
/// @param module 模块名（如 "referee"）。
/// @param key 开关键名（如 "enable"）。
/// @return 显式配置为 0 返回 false；其余情况（缺模块/缺键/文件缺失/
///         空指针输入）一律返回 true。
bool switch_enabled(const char *module, const char *key);

} // namespace switch_cfg
