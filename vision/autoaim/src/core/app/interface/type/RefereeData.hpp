#pragma once
#include <cstdint>

// 冻结协议源: /home/ben/VSG/reference/rm_vision_ws/src/rm_serial_driver/include/rm_serial_driver/packet.hpp
//   ReceivePacketAllRobotHP (0x5B, 35B) / ReceivePacketGameStatus (0x5C, 6B) / ReceivePacketRobotStatus (0x5D, 10B)
// 血量字段命名对齐 rm_decision_interfaces/msg/AllRobotHP.msg
struct RefereeData
{
    // 0x5B —— 16 个 uint16 血量
    uint16_t red_1_robot_hp = 0;
    uint16_t red_2_robot_hp = 0;
    uint16_t red_3_robot_hp = 0;
    uint16_t red_4_robot_hp = 0;
    uint16_t red_5_robot_hp = 0;
    uint16_t red_7_robot_hp = 0;
    uint16_t red_outpost_hp = 0;
    uint16_t red_base_hp = 0;
    uint16_t blue_1_robot_hp = 0;
    uint16_t blue_2_robot_hp = 0;
    uint16_t blue_3_robot_hp = 0;
    uint16_t blue_4_robot_hp = 0;
    uint16_t blue_5_robot_hp = 0;
    uint16_t blue_7_robot_hp = 0;
    uint16_t blue_outpost_hp = 0;
    uint16_t blue_base_hp = 0;

    // 0x5C —— 比赛状态
    uint8_t game_progress = 0;
    uint16_t stage_remain_time = 0;

    // 0x5D —— 机器人状态
    uint8_t robot_id = 0;
    uint16_t current_hp = 0;
    uint16_t shooter_heat = 0;
    bool team_color = false;   // 0=红 1=蓝
    bool is_attacked = false;
};
