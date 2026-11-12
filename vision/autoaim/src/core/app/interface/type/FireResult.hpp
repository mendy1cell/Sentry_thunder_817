#pragma once
#include <array>
#include <cstdint>
#include <string_view>
#include <utility>

#include "type/ECSData.hpp"


struct FireResult
{
    AimMode mode;
    double  yaw = 0.0;
    double  pitch = 0.0;
    bool is_find_target = false;
    bool is_enable_fire = false;
    bool is_find_buff = false;
    bool is_keep_shooting = true;

    // 0xA5 目标状态子结构（冻结协议 SendPacketVision 全字段，见 packet.hpp）
    struct TargetState
    {
        bool tracking = false;
        bool allow_fire = false;
        uint8_t id = 0;                          // 字符串→uint8 编码，见 kTargetIdMap
        uint8_t armors_num = 0;
        std::array<float, 12> state{};           // x,y,z,yaw,vx,vy,vz,v_yaw,r1,r2,dz,dz2
    };
    TargetState target;

    // 0xA6 rune 命令组（冻结协议 SendPacketRune 全字段，见 packet.hpp）
    struct RuneCmd
    {
        double yaw = 0.0;
        double pitch = 0.0;
        double yaw_diff = 0.0;
        double pitch_diff = 0.0;
        double distance = 0.0;
        bool fire_advice = false;
    };
    RuneCmd rune_cmd;

    // 目标选择来源标记（前端 TrackResult / 后端盲跟）
    enum class SelectionSource
    {
        None,
        Front,
        Rear
    };
    SelectionSource selection = SelectionSource::None;
};

// 0xA5 id 字段字符串→uint8 映射表（对齐 rm_serial_driver.cpp:510-512 ID_UNIT8_MAP）
inline constexpr std::array<std::pair<std::string_view, uint8_t>, 10> kTargetIdMap = {{
    {"", 0}, {"outpost", 0}, {"1", 1}, {"2", 2}, {"3", 3},
    {"4", 4}, {"5", 5}, {"guard", 6}, {"base", 7}, {"base_big", 7}
}};
