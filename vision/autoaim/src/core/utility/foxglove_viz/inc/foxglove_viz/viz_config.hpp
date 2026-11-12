#pragma once

// 可视化配置（config/visualize.json）——foxglove_viz 的配置读取组件。
//
// 配置内容（全库用 0/1 整数，与 power_rune.json 家风一致，不用 true/false）：
//   enable              总闸：关闭后库内全部发布路径（DataPublisher::publish_impl、
//                       ScenePublisher::publish、ImagePublisher::publish_jpeg，
//                       含 third_party/power_rune 经由这些类的发布）直接
//                       return false，零可视化开销。
//   windows.enable      OpenCV 本地窗口开关。启动一次性生效——main 在
//                       ImgViz::init 前调用 windows_enabled() 读取一次并永久
//                       缓存；窗口线程不热切换，运行中改此键只影响下次启动。
//                       语义继承自已删除的 runtime_config.json "visualize" 键
//                       （原 docs/STARTUP.md:174-178）。
//   foxglove.host/port  WebSocket server 绑定地址；由 global_foxglove_server()
//                       构造时一次性读取——port 热改不重绑，重启进程生效。
//   modules.<module>.<key>  模块级开关，如 ("detector","image_front")。
//
// 热重载：enable / modules / foxglove 随查询刷新（mtime 检测限频 ≥1s 一次，
// 参照 HikCameraManagerBase 的 1Hz 模式；复用 ReJson 的 mtime 检测与
// “坏文件保留上一份好配置”语义）。文件缺失或从未成功加载时用内置默认值
// （enable=1、windows.enable=1、host=0.0.0.0、port=8765、modules 空）并打
// 一次 WARNING；文件修好后下次 mtime 变化自动重读。可视化是调试设施，
// 本组件任何公开函数都不抛异常，绝不让它拖垮机器人主程序。
//
// 线程安全：内部单例持 mutex，所有公开函数返回值拷贝，可被多插件线程并发调用。
//
// 配置定位：/proc/self/exe 的 canonical 路径 → parent_path().parent_path() /
// "config" / "visualize.json"（与 main.cpp 的 runtime_config 定位同款；
// foxglove_viz 属 core 层，不引用 app_plugin 的 paths.hpp）。

#include <cstdint>
#include <map>
#include <string>

#include <opencv2/core/persistence.hpp>

namespace foxglove_viz::viz
{

/// @brief visualize.json 的解析结果（纯数据）。
struct VizConfig
{
    /// 总闸。
    bool enable = true;
    /// OpenCV 窗口开关（启动一次性读取，运行期不热切换）。
    bool windows_enable = true;
    /// Foxglove WebSocket server 绑定 host。
    std::string host = "0.0.0.0";
    /// Foxglove WebSocket server 绑定 port。
    std::uint16_t port = 8765;
    /// 模块级开关表：module → key → 是否发布。
    std::map<std::string, std::map<std::string, bool>> modules;
};

/// @brief 纯解析函数（可单测，tests/viz_config_test.cpp）。
///
/// 缺键一律用 VizConfig 默认值；类型错误、port 越界等抛 std::runtime_error
/// （消息带 [VizConfig] 前缀）。单例包装层捕获该异常并降级为 WARNING。
///
/// @param root 配置根节点（cv::FileStorage::root()）。
/// @return 解析结果。
VizConfig parseVizConfig(const cv::FileNode &root);

/// @brief 可视化总闸（热重载）。已内置在各 publisher 发布路径第一行，调用方无需重复判断。
/// @return 总闸开启返回 true。
bool enabled();

/// @brief 模块级开关查询（热重载），如 ("detector", "image_front")。
/// @param module 模块名（如 "detector"）。
/// @param key 开关键名（如 "image_front"）。
/// @return 模块与键都存在且值为 1 返回 true；模块或键缺失返回 false。
/// @note 本函数不叠加总闸：总闸由各 publisher 发布路径（DataPublisher::publish_impl /
///       ScenePublisher::publish / ImagePublisher::publish_jpeg）第一行内置。
bool topic_enabled(const char *module, const char *key);

/// @brief OpenCV 窗口开关：进程内首次调用时读取一次并永久缓存（窗口线程不热切换，
/// 运行期改配置只影响下次启动）。main 在 ImgViz::init 前调用。
/// @return 窗口开启返回 true。
bool windows_enabled();

/// @brief Foxglove WebSocket server 绑定 host（当前配置的拷贝）。
/// @return host 字符串。
std::string host();

/// @brief Foxglove WebSocket server 绑定 port（当前配置的拷贝）。
/// @return 端口号。
std::uint16_t port();

} // namespace foxglove_viz::viz
