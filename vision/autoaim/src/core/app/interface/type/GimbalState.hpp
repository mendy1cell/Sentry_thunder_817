#pragma once

// 冻结协议源: /home/ben/VSG/reference/rm_vision_ws/src/rm_serial_driver/include/rm_serial_driver/packet.hpp
//   ReceivePacketGimbalState (0x5E, 24B) 镜像
struct GimbalState
{
    bool small_yaw_ready = false;
    double roll = 0.0;
    double pitch = 0.0;
    double small_yaw_abs = 0.0;
    double big_yaw_abs = 0.0;
    double small_yaw_rel = 0.0;
};
