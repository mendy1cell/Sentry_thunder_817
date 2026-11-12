#pragma once

// MockReceiveDecoder 配置解析 + 校验（declare() fail-fast 的纯函数部分，
// 可单测：tests/receive_decoder_test.cpp §7）。
//
// 键语义（config/plugins/MockReceiveDecoder.json）：
//   rate_hz     合成 ECSData 发布频率（1~1000 Hz，缺省 100）
//   team_color  己方色（"Red"/"Blue"，大小写不敏感；缺省 Red）。敌方色由
//               receive_decoder::opposite(team_color) 推导——与真解码器的
//               裁判优先链（resolve_enemy_color）共用同一原语；Mock 模拟
//               "裁判已定我方色" 的稳态。旧键 my_color（敌方色语义）已
//               废弃：静默忽略，缺省即我方 Red（docs/MIGRATION_NOTES.md §10）。
//   rune_enable 0x5A rune_enable 位模拟（true → mode=SmallRune）
//   yaw/pitch/roll 云台固定姿态覆盖值
//
// 与 receive_decoder/config.hpp 同款兜底：OpenCV 4.6 FileStorage 对无头
// 标准格式探测不稳定，统一读入内存后经 MEMORY 打开；JSON 原样、其余补
// "%YAML:1.0\n---\n" 后再解析。

#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

#include <opencv2/core.hpp>
#include <opencv2/core/persistence.hpp>

#include "type/ECSData.hpp"

namespace receive_decoder
{

struct MockReceiveDecoderConfig
{
    int rate_hz = 100;                // 合成 ECSData 发布频率（1~1000 Hz）
    MyColor team_color = MyColor::Red; // 己方色语义（缺省 Red → 敌方 Blue，
                                       // 与旧 my_color=Blue 缺省的检测行为等价）
    bool rune_enable = false;         // 0x5A rune_enable 位：true → mode=SmallRune
                                      //（to_aim_mode 映射，rune 链模式门控走通）
    double yaw = 0.0;                 // 云台固定姿态覆盖值
    double pitch = 0.0;
    double roll = 0.0;
};

// 配置解析 + 校验。失败抛 std::runtime_error（带 [MockReceiveDecoder] 前缀
// 与字段名）；缺键回落结构体默认值。
inline MockReceiveDecoderConfig load_mock_config(const std::filesystem::path &path)
{
    std::ifstream file(path);
    if (!file)
        throw std::runtime_error("[MockReceiveDecoder] failed to open config: " + path.string());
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
        throw std::runtime_error("[MockReceiveDecoder] malformed config '" + path.string() +
                                 "': " + e.what());
    }
    if (!storage.isOpened())
        throw std::runtime_error("[MockReceiveDecoder] failed to parse config: " + path.string());

    MockReceiveDecoderConfig config{};

    const cv::FileNode rate_node = storage["rate_hz"];
    if (!rate_node.empty())
    {
        int rate = 0;
        rate_node >> rate;
        config.rate_hz = rate;
    }
    if (config.rate_hz <= 0 || config.rate_hz > 1000)
        throw std::runtime_error("[MockReceiveDecoder] config 'rate_hz' must be within (0, 1000], "
                                 "got " +
                                 std::to_string(config.rate_hz));

    const cv::FileNode color_node = storage["team_color"];
    if (!color_node.empty())
    {
        std::string color;
        color_node >> color;
        if (color == "Red" || color == "red" || color == "RED")
            config.team_color = MyColor::Red;
        else if (color == "Blue" || color == "blue" || color == "BLUE")
            config.team_color = MyColor::Blue;
        else
            throw std::runtime_error("[MockReceiveDecoder] config 'team_color' must be 'Red' or "
                                     "'Blue', got '" + color + "'");
    }

    const cv::FileNode rune_node = storage["rune_enable"];
    if (!rune_node.empty())
    {
        int rune_enable = 0;
        rune_node >> rune_enable;
        config.rune_enable = (rune_enable != 0);
    }

    const cv::FileNode yaw_node = storage["yaw"];
    if (!yaw_node.empty())
        yaw_node >> config.yaw;
    const cv::FileNode pitch_node = storage["pitch"];
    if (!pitch_node.empty())
        pitch_node >> config.pitch;
    const cv::FileNode roll_node = storage["roll"];
    if (!roll_node.empty())
        roll_node >> config.roll;
    if (!std::isfinite(config.yaw) || !std::isfinite(config.pitch) || !std::isfinite(config.roll))
        throw std::runtime_error("[MockReceiveDecoder] config 'yaw/pitch/roll' must be finite "
                                 "numbers");

    return config;
}

} // namespace receive_decoder
