#pragma once

// TX 帧编码器（纯函数，可单测）—— 0xA5 / 0xA4 / 0xA3。
// 字节级冻结契约：字段序/位域/尺寸/CRC 全部经由 common/protocol/packet.hpp 的
// 冻结结构体构造（与 rm_serial_driver.cpp 的 sendDataVision / sendDataTwist /
// sendRobotControl 逐字段对齐），禁止手写字节打包，保证 TX 字节序零偏差。
// 移植源: /home/ben/VSG/reference/rm_vision_ws/src/rm_serial_driver/src/rm_serial_driver.cpp

#include <cstdint>
#include <string_view>
#include <vector>

#include "switch_config/switch_config.hpp"
#include "type/ChassisCommand.hpp"
#include "type/FireResult.hpp"

namespace send_encoder
{

class PacketEncoder
{
public:
    // 0xA5 SendPacketVision（48B）：TargetState 位域 + 11 float（x,y,z,yaw,vx,
    // vy,vz,v_yaw,r1,r2,dz）+ CRC16，byte1 位域按方言分支（双方言权威见
    // packet.hpp）：
    //   Sentry    tracking bit0 / allow_fire bit1 / id bits2-4 / armors_num
    //             bits5-7（SendPacketVision，字节级冻结锚点）
    //   Warehouse tracking bit0 / id bits1-3 / armors_num bits4-6 / bit7 恒 0
    //             （SendPacketVisionWarehouse）；无 allow_fire 位——输入的
    //             allow_fire 被丢弃（发火决策在 MCU 侧）
    // 方言作为参数显式传入（可测性：单测直接驱动两种方言，不读单例）；
    // 缺省 Sentry = 既有调用点字节级不变。id 先经 kTargetIdMap 查表编码
    // （见 encode_target_id），此处对 3 bit 域做掩码防护。state[11] 内部
    // 保留、不上线（MCU 401 方言，见 docs/PROTOCOL_401_ALIGNMENT.md）。
    static std::vector<std::uint8_t> encode_vision(
        const FireResult &fire, switch_cfg::Dialect dialect = switch_cfg::Dialect::Sentry);

    // 0xA6 SendPacketRune（24B）：yaw / pitch / yaw_diff / pitch_diff / distance
    // (5×float) + fire_advice (bool) + CRC16。对齐 rm_serial_driver.cpp
    // sendDataRune 字段序（packet.hpp:70-79）。
    static std::vector<std::uint8_t> encode_rune(const FireResult &fire);

    // 0xA4 SendPacketTwist（27B）：linear_x / linear_y / angular_z；linear_z /
    // angular_x / angular_y 补 0（ChassisCommand 无对应字段，对齐原 Twist
    // 消息缺省值语义）。
    static std::vector<std::uint8_t> encode_chassis(const ChassisCommand &cmd);

    // 0xA3 SendPacketRobotControl（8B）：stop_gimbal_scan + chassis_spin_vel。
    static std::vector<std::uint8_t> encode_robot_control(const ChassisCommand &cmd);

    // 目标 id 字符串 → uint8（kTargetIdMap 单一事实来源）。对齐原
    // ID_UNIT8_MAP.at() 语义：未知 id 抛 std::out_of_range，由调用方错误契约兜底。
    static std::uint8_t encode_target_id(std::string_view target_id);
};

} // namespace send_encoder
