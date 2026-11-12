#pragma once

// config/plugins/SimLink.json 的解析（三个仿真插件共用一份配置）。
//
// 键语义:
//   channel            仿真 IPC 通道名，必须与 Godot 侧 [ipc].channel 一致
//   command_rate_hz    SimCommandTx 控制循环频率（下位机 AutoAimConsole 的等价周期）
//   packet_timeout     0xA5 目标包超过多少秒没更新就当 USB 断流（保持当前位置、不开火）
//   use_sim_weapon     true: 弹速/重力每周期取仿真 state.weapon；false: 用 mcu.v0 / mcu.gravity
//   camera_roi         SimCameraSource 从仿真全幅图里裁出的区域，需与 CameraManager.json
//                      的 roi_* 一致（ThunderDetector 会把检测点平移回全图坐标）；
//                      roi_width 或 roi_height 为 0 表示不裁
//   mcu.*              下位机弹道/开火参数，缺省值 = 实车 new404 宏常量；仿真差异化的部分
//                      （k、z_static、yaw/pitch_offset）由 config/plugins/SimLink.json 覆盖
//
// 与其他插件一致: 解析失败/取值非法在 declare() 抛 std::runtime_error，启动干净中止。

#include <filesystem>
#include <string>

#include "auto_aim.hpp"

namespace sim_plugin
{

struct CameraRoi
{
    int offset_x = 0;
    int offset_y = 112;
    int width = 1440;
    int height = 800;
};

struct SimConfig
{
    std::string channel = "default";
    double command_rate_hz = 100.0;
    double packet_timeout = 0.25;
    bool use_sim_weapon = true;
    CameraRoi camera_roi;
    mcu::AutoAimConfig mcu;
};

SimConfig loadSimConfig(const std::filesystem::path &path);

} // namespace sim_plugin
