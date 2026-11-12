#pragma once

// 冻结协议源: /home/ben/VSG/reference/rm_vision_ws/src/rm_serial_driver/include/rm_serial_driver/packet.hpp
//   SendPacketTwist (0xA4, 27B) / SendPacketRobotControl (0xA3, 8B)
struct ChassisCommand
{
    double linear_x = 0.0;
    double linear_y = 0.0;
    double angular_z = 0.0;
    bool stop_gimbal_scan = false;
    float chassis_spin_vel = 0.f;
};
