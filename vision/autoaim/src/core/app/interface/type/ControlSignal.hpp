#pragma once

#include "type/ECSData.hpp"

// 冻结协议源: /home/ben/VSG/reference/rm_vision_ws/src/rm_serial_driver/include/rm_serial_driver/packet.hpp
//   ReceivePacketVision (0x5A) 的 bit 信号域
struct ControlSignal
{
    MyColor detect_color;                     // 待检测敌方颜色（0=红,1=蓝）
    bool detect_color_changed = false;
    bool reset_tracker = false;
    bool rune_enable = false;
};
