// TX 帧编码器实现 —— 全部经 packet.hpp 冻结结构体构造，字节级对齐 rm_serial_driver:
//   sendDataVision  → SendPacketVision    (0xA5, 52B)  rm_serial_driver.cpp:508-547（权威已更替为
//                                                       MCU 404 方言 usb_task.h ReceivedPacketVision_s，
//                                                       52B/12 float 含 dz2）
//   sendDataTwist   → SendPacketTwist      (0xA4, 27B)  rm_serial_driver.cpp:839-862
//   sendRobotControl→ SendPacketRobotControl(0xA3, 8B)  rm_serial_driver.cpp:864-881

#include "packet_encoder.hpp"

#include <stdexcept>
#include <string>

#include "protocol/crc.hpp"
#include "protocol/packet.hpp"

namespace send_encoder
{

namespace
{
// 0xA5 公共尾部：12 个 float 字段序 + CRC16 追加——两个方言完全相同
// （铁律：字段序/字节序/CRC 算法一字不动），仅 byte1 位域布局不同。
template <typename PacketT>
void fill_vision_common(PacketT &packet, const FireResult &fire)
{
    packet.x = fire.target.state[0];
    packet.y = fire.target.state[1];
    packet.z = fire.target.state[2];
    packet.yaw = fire.target.state[3];
    packet.vx = fire.target.state[4];
    packet.vy = fire.target.state[5];
    packet.vz = fire.target.state[6];
    packet.v_yaw = fire.target.state[7];
    packet.r1 = fire.target.state[8];
    packet.r2 = fire.target.state[9];
    packet.dz = fire.target.state[10];
    packet.dz2 = fire.target.state[11];
    // 12 维全量上线（MCU 404 方言 52B；dz2 参与 MCU 侧 GimbalControlInit 弹道
    // 解算，见 docs/PROTOCOL_404_ALIGNMENT.md）。
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<std::uint8_t *>(&packet), sizeof(packet));
}
} // namespace

std::vector<std::uint8_t> PacketEncoder::encode_vision(const FireResult &fire,
                                                       switch_cfg::Dialect dialect)
{
    if (dialect == switch_cfg::Dialect::Warehouse)
    {
        // warehouse 方言（thunde_warehouse_2025 Usart_task.h）：
        //   tracking(bit0) | id(bits1-3) | armors_num(bits4-6) | bit7 恒 0；
        //   无 allow_fire 位——输入的 allow_fire 被丢弃（发火决策在 MCU 侧）。
        frame_protocol::SendPacketVisionWarehouse packet;
        packet.tracking = fire.target.tracking;
        packet.id = static_cast<std::uint8_t>(fire.target.id) & 0x07u;                // bits 1-3
        packet.armors_num = static_cast<std::uint8_t>(fire.target.armors_num) & 0x07u; // bits 4-6
        packet.reserved = 0u;                                                         // bit7 恒 0
        fill_vision_common(packet, fire);
        return frame_protocol::toVector(packet);
    }

    // sentry 方言（thunder_sentry_new404 usb_task.h，字节级冻结锚点，勿动）：
    //   tracking(bit0) | allow_fire(bit1) | id(bits2-4) | armors_num(bits5-7)
    frame_protocol::SendPacketVision packet;
    packet.tracking = fire.target.tracking;
    packet.allow_fire = fire.target.allow_fire;
    packet.id = static_cast<std::uint8_t>(fire.target.id) & 0x07u;                // bits 2-4
    packet.armors_num = static_cast<std::uint8_t>(fire.target.armors_num) & 0x07u; // bits 5-7
    fill_vision_common(packet, fire);
    return frame_protocol::toVector(packet);
}

std::vector<std::uint8_t> PacketEncoder::encode_rune(const FireResult &fire)
{
    frame_protocol::SendPacketRune packet;
    packet.yaw = static_cast<float>(fire.rune_cmd.yaw);
    packet.pitch = static_cast<float>(fire.rune_cmd.pitch);
    packet.yaw_diff = static_cast<float>(fire.rune_cmd.yaw_diff);
    packet.pitch_diff = static_cast<float>(fire.rune_cmd.pitch_diff);
    packet.distance = static_cast<float>(fire.rune_cmd.distance);
    packet.fire_advice = fire.rune_cmd.fire_advice;
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<std::uint8_t *>(&packet), sizeof(packet));
    return frame_protocol::toVector(packet);
}

std::vector<std::uint8_t> PacketEncoder::encode_chassis(const ChassisCommand &cmd)
{
    frame_protocol::SendPacketTwist packet;
    packet.linear_x = static_cast<float>(cmd.linear_x);
    packet.linear_y = static_cast<float>(cmd.linear_y);
    packet.linear_z = 0.0f;
    packet.angular_x = 0.0f;
    packet.angular_y = 0.0f;
    packet.angular_z = static_cast<float>(cmd.angular_z);
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<std::uint8_t *>(&packet), sizeof(packet));
    return frame_protocol::toVector(packet);
}

std::vector<std::uint8_t> PacketEncoder::encode_robot_control(const ChassisCommand &cmd)
{
    frame_protocol::SendPacketRobotControl packet;
    packet.stop_gimbal_scan = cmd.stop_gimbal_scan;
    packet.chassis_spin_vel = cmd.chassis_spin_vel;
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<std::uint8_t *>(&packet), sizeof(packet));
    return frame_protocol::toVector(packet);
}

std::uint8_t PacketEncoder::encode_target_id(std::string_view target_id)
{
    for (const auto &[key, value] : kTargetIdMap)
        if (key == target_id)
            return value;
    // 对齐原 ID_UNIT8_MAP.at() 的 out_of_range 语义
    throw std::out_of_range("[PacketEncoder] unknown target id: '" + std::string(target_id) + "'");
}

} // namespace send_encoder
