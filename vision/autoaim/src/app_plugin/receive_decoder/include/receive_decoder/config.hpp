#pragma once

// ReceiveDecoder 插件参数文件（config/plugins/ReceiveDecoder.json）解析与校验。
// 错误契约（G8 #1）：解析+校验在 declare() 内完成（主线程、线程启动前），
// 任何失败直接抛异常干净中止启动。纯函数实现，供插件与单测共用。
//
// 参数移植源: rm_vision_ws/src/rm_vision_bringup/config/node_params.yaml /serial_driver 块
//   timestamp_offset: 0.006 / device_name: /dev/ttyACM0 / baud_rate: 115200

#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

#include <opencv2/core.hpp>
#include <opencv2/core/persistence.hpp>

#include "common/paths.hpp"

namespace receive_decoder
{

struct ReceiveDecoderConfig
{
    std::string device;                    // 串口设备路径（只读方向打开）
    int baud = 115200;                     // 冻结链路唯一合法值
    double timestamp_offset = 0.006;       // 备用字段（预留：rm_vision 原 TF 时间戳偏移；
                                           // 本迁移的时间同步策略改为收包时刻快照，不应用）
};

// 解析 + 校验。失败抛 std::runtime_error（带 [ReceiveDecoder] 前缀与字段名）。
// cv::FileStorage 对坏 JSON 会直接抛 cv::Exception，这里统一归一为
// std::runtime_error，保证 declare() 的 fail-fast 异常类型可预期。
inline ReceiveDecoderConfig load_config(const std::filesystem::path &path)
{
    // 本机 OpenCV 4.6 的 FileStorage 打开文件时对无头标准格式探测不稳定，且对
    // 标准 YAML 直接抛 "Input file is invalid"。统一读入内存后经 MEMORY 打开：
    //   - JSON（首非空白字符为 '{'）：保持原样即可解析（探测 20/20 稳定，
    //     见 .omo/evidence/fix-receive_decoder-flaky.txt）；
    //   - 其余（标准 YAML）：补 OpenCV 方言头 "%YAML:1.0\n---\n" 后再解析
    //     （对齐 planner_config.hpp load_rear_intrinsics 与 common/camera_info.hpp
    //     loadCameraInfoYaml）。注意不能给 JSON 补 YAML 头——会把它按 OpenCV
    //     YAML 方言解析导致字段读不出。
    std::ifstream file(path);
    if (!file)
        throw std::runtime_error("[ReceiveDecoder] failed to open config: " + path.string());
    std::ostringstream buffer;
    buffer << file.rdbuf();
    std::string content = buffer.str();
    if (content.rfind("%YAML", 0) != 0)
    {
        const auto first = content.find_first_not_of(" \t\r\n");
        const bool is_json = first != std::string::npos && content[first] == '{';
        if (!is_json)
            content = "%YAML:1.0\n---\n" + content;
    }

    cv::FileStorage storage;
    try
    {
        storage.open(content, cv::FileStorage::READ | cv::FileStorage::MEMORY);
    }
    catch (const cv::Exception &e)
    {
        throw std::runtime_error("[ReceiveDecoder] malformed config '" + path.string() +
                                 "': " + e.what());
    }
    if (!storage.isOpened())
        throw std::runtime_error("[ReceiveDecoder] failed to parse config: " + path.string());

    ReceiveDecoderConfig config{};

    const cv::FileNode device_node = storage["device"];
    if (device_node.empty() || !device_node.isString())
        throw std::runtime_error("[ReceiveDecoder] config '" + path.string() +
                                 "' must contain a string field 'device'");
    device_node >> config.device;
    if (config.device.empty())
        throw std::runtime_error("[ReceiveDecoder] config 'device' must be a non-empty path");

    const cv::FileNode baud_node = storage["baud"];
    if (!baud_node.empty())
    {
        int baud = 0;
        baud_node >> baud;
        config.baud = baud;
    }
    if (config.baud != 115200)
        throw std::runtime_error("[ReceiveDecoder] config 'baud' must be 115200 (frozen serial "
                                 "link, termios authority: common/serial_port.cpp), got " +
                                 std::to_string(config.baud));

    const cv::FileNode offset_node = storage["timestamp_offset"];
    if (!offset_node.empty())
        offset_node >> config.timestamp_offset;
    if (!std::isfinite(config.timestamp_offset) || std::fabs(config.timestamp_offset) >= 10.0)
        throw std::runtime_error("[ReceiveDecoder] config 'timestamp_offset' must be a finite "
                                 "value within (-10, 10) seconds");

    return config;
}

// 配置文件定位：统一走 common/paths.hpp（可执行文件相对；output/app → <repo>/config/）。
inline std::filesystem::path default_config_path()
{
    return common::pluginConfigPath("ReceiveDecoder.json");
}

} // namespace receive_decoder
