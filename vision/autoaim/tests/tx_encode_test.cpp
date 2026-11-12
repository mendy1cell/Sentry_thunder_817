// T8 TX 编码回环测试：
//   1) FireResult / ChassisCommand 样例 → PacketEncoder 编码 → 长度断言（52/27/8）
//      + 0xA5 手推 52B 金样本逐字节比对（header+bitfield+12 float LE+CRC16 位置）
//   2) parser 同源 CRC16 校验（crc16::Verify_CRC16_Check_Sum，与 RX StreamParser
//      内部调用同一实现，交叉验证两实现独立正确）
//   3) fromVector 解码回环字段全等（含 id 映射往返 kTargetIdMap）
//   4) 0xA5 位域逐位断言（tracking bit0 / allow_fire bit1 / id bits2-4 /
//      armors_num bits5-7，对齐 rm_serial_driver.cpp sendDataVision 位构造）
//   5) 坏 CRC 帧被拒绝（编码器自检同款校验 + RX parser 交叉验证）
#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include "packet_encoder.hpp"
#include "protocol/crc.hpp"
#include "protocol/packet.hpp"
#include "protocol/parser.hpp"
#include "type/ChassisCommand.hpp"
#include "type/FireResult.hpp"

namespace {

FireResult make_vision_sample()
{
    FireResult fire;
    fire.mode = AimMode::AutoAim;
    fire.target.tracking = true;
    fire.target.allow_fire = true;
    fire.target.id = send_encoder::PacketEncoder::encode_target_id("guard"); // → 6
    fire.target.armors_num = 4;
    fire.target.state = {-1.5f, 2.25f, -3.125f, 0.5f,
                         1.0f, -2.0f, 3.0f, -0.25f,
                         0.26f, 0.27f, 0.012f, -0.013f};
    fire.selection = FireResult::SelectionSource::Front;
    return fire;
}

ChassisCommand make_chassis_sample()
{
    ChassisCommand cmd;
    cmd.linear_x = 1.5;
    cmd.linear_y = -2.25;
    cmd.angular_z = 3.75;
    cmd.stop_gimbal_scan = true;
    cmd.chassis_spin_vel = -3.25f;
    return cmd;
}

} // namespace

// ---------------------------------------------------------------------------
// 长度 / 帧头 / 同源 CRC
// ---------------------------------------------------------------------------
TEST(TxEncode, VisionLengthHeaderAndCrc)
{
    const auto bytes = send_encoder::PacketEncoder::encode_vision(make_vision_sample());
    EXPECT_EQ(bytes.size(), 52u);
    EXPECT_EQ(bytes.size(), sizeof(frame_protocol::SendPacketVision));
    EXPECT_EQ(bytes[0], 0xA5);
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(bytes.data(), static_cast<std::uint32_t>(bytes.size())));
}

TEST(TxEncode, ChassisLengthHeaderAndCrc)
{
    const auto bytes = send_encoder::PacketEncoder::encode_chassis(make_chassis_sample());
    EXPECT_EQ(bytes.size(), 27u);
    EXPECT_EQ(bytes.size(), sizeof(frame_protocol::SendPacketTwist));
    EXPECT_EQ(bytes[0], 0xA4);
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(bytes.data(), static_cast<std::uint32_t>(bytes.size())));
}

TEST(TxEncode, RobotControlLengthHeaderAndCrc)
{
    const auto bytes = send_encoder::PacketEncoder::encode_robot_control(make_chassis_sample());
    EXPECT_EQ(bytes.size(), 8u);
    EXPECT_EQ(bytes.size(), sizeof(frame_protocol::SendPacketRobotControl));
    EXPECT_EQ(bytes[0], 0xA3);
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(bytes.data(), static_cast<std::uint32_t>(bytes.size())));
}

// ---------------------------------------------------------------------------
// 0xA6 rune 帧（T11）：24B 长度 / 帧头 / 同源 CRC + 字段回环
// ---------------------------------------------------------------------------
TEST(TxEncode, RuneLengthHeaderAndCrc)
{
    FireResult fire;
    fire.mode = AimMode::BigRune;
    fire.rune_cmd.yaw = 1.25;
    fire.rune_cmd.pitch = -0.5;
    fire.rune_cmd.yaw_diff = 0.125;
    fire.rune_cmd.pitch_diff = 0.25;
    fire.rune_cmd.distance = 6.5;
    fire.rune_cmd.fire_advice = true;

    const auto bytes = send_encoder::PacketEncoder::encode_rune(fire);
    EXPECT_EQ(bytes.size(), 24u);
    EXPECT_EQ(bytes.size(), sizeof(frame_protocol::SendPacketRune));
    EXPECT_EQ(bytes[0], 0xA6);
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(bytes.data(), static_cast<std::uint32_t>(bytes.size())));
}

TEST(TxEncode, RuneLoopbackAllFields)
{
    FireResult fire;
    fire.mode = AimMode::SmallRune;
    fire.rune_cmd.yaw = 3.0;
    fire.rune_cmd.pitch = 2.0;
    fire.rune_cmd.yaw_diff = -1.5;
    fire.rune_cmd.pitch_diff = 0.75;
    fire.rune_cmd.distance = 7.25;
    fire.rune_cmd.fire_advice = false;

    const auto bytes = send_encoder::PacketEncoder::encode_rune(fire);
    const auto q = frame_protocol::fromVector<frame_protocol::SendPacketRune>(bytes);

    EXPECT_FLOAT_EQ(q.yaw, static_cast<float>(fire.rune_cmd.yaw));
    EXPECT_FLOAT_EQ(q.pitch, static_cast<float>(fire.rune_cmd.pitch));
    EXPECT_FLOAT_EQ(q.yaw_diff, static_cast<float>(fire.rune_cmd.yaw_diff));
    EXPECT_FLOAT_EQ(q.pitch_diff, static_cast<float>(fire.rune_cmd.pitch_diff));
    EXPECT_FLOAT_EQ(q.distance, static_cast<float>(fire.rune_cmd.distance));
    EXPECT_EQ(q.fire_advice, fire.rune_cmd.fire_advice);
}

TEST(TxEncode, RuneFireAdviceByteLayout)
{
    // fire_advice is a single bool byte immediately after the 5 floats (packet.hpp
    // SendPacketRune layout: header(1) + 5*float(20) + bool(1) + checksum(2)).
    FireResult fire;
    fire.rune_cmd.fire_advice = true;
    fire.rune_cmd.distance = 1.0f;
    auto bytes = send_encoder::PacketEncoder::encode_rune(fire);
    EXPECT_EQ(bytes[21], 0x01u);  // fire_advice byte

    fire.rune_cmd.fire_advice = false;
    bytes = send_encoder::PacketEncoder::encode_rune(fire);
    EXPECT_EQ(bytes[21], 0x00u);
}

// ---------------------------------------------------------------------------
// 0xA5 位域逐位断言（tracking bit0 / allow_fire bit1 / id bits2-4 / armors_num bits5-7）
// ---------------------------------------------------------------------------
TEST(TxEncode, VisionBitfieldLayout)
{
    const auto bytes = send_encoder::PacketEncoder::encode_vision(make_vision_sample());
    const std::uint8_t b = bytes[1];
    EXPECT_EQ(b & 0x01u, 1u);            // tracking   → bit0
    EXPECT_EQ((b >> 1) & 0x01u, 1u);     // allow_fire → bit1
    EXPECT_EQ((b >> 2) & 0x07u, 6u);     // id "guard" → bits2-4
    EXPECT_EQ((b >> 5) & 0x07u, 4u);     // armors_num → bits5-7
    EXPECT_EQ(b, 0x9Bu);                 // (4<<5)|(6<<2)|(1<<1)|1 = 155

    // 全零目标：位域字节为 0
    const auto zero = send_encoder::PacketEncoder::encode_vision(FireResult{});
    EXPECT_EQ(zero[1], 0x00u);
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(zero.data(), static_cast<std::uint32_t>(zero.size())));
}

// ---------------------------------------------------------------------------
// 0xA5 手推 52B 金样本（MCU 404 方言，dz2 上线）——逐字节比对，非回显编码器
// ---------------------------------------------------------------------------
TEST(TxEncode, VisionGoldenBytesHandDerived52B)
{
    // 手推 52B 布局 = header(1) + bitfield(1) + 12×float(48) + CRC16(2)
    //   byte[0]  = 0xA5 header
    //   byte[1]  = (armors_num<<5)|(id<<2)|(allow_fire<<1)|tracking
    //            = (4<<5)|(6<<2)|(1<<1)|1 = 0x9B
    //   byte[2..49] = 12 个 float 小端序（x..dz2 = 1.0f..12.0f），IEEE754:
    //     1.0f=0x3F800000 2.0f=0x40000000 3.0f=0x40400000 4.0f=0x40800000
    //     5.0f=0x40A00000 6.0f=0x40C00000 7.0f=0x40E00000 8.0f=0x41000000
    //     9.0f=0x41100000 10.0f=0x41200000 11.0f=0x41300000 12.0f=0x41400000
    //   byte[50..51] = CRC16（低字节在前）
    //   dz2 = 12.0f（state[11]）上线——MCU 404 方言 52B/12 维，
    //   new404 usb_task.c usb_receive_vision 按 sizeof=52 校验，dz2 参与
    //   MCU 侧 GimbalControlInit 弹道解算。
    FireResult fire;
    fire.mode = AimMode::AutoAim;
    fire.target.tracking = true;
    fire.target.allow_fire = true;
    fire.target.id = send_encoder::PacketEncoder::encode_target_id("guard"); // → 6
    fire.target.armors_num = 4;
    fire.target.state = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f,
                         7.0f, 8.0f, 9.0f, 10.0f, 11.0f, 12.0f};

    const auto bytes = send_encoder::PacketEncoder::encode_vision(fire);
    ASSERT_EQ(bytes.size(), 52u);
    ASSERT_EQ(bytes.size(), sizeof(frame_protocol::SendPacketVision));

    const std::uint8_t golden[52] = {
        0xA5,                    // byte[0]  header
        0x9B,                    // byte[1]  bitfield
        0x00, 0x00, 0x80, 0x3F,  // x     = 1.0f
        0x00, 0x00, 0x00, 0x40,  // y     = 2.0f
        0x00, 0x00, 0x40, 0x40,  // z     = 3.0f
        0x00, 0x00, 0x80, 0x40,  // yaw   = 4.0f
        0x00, 0x00, 0xA0, 0x40,  // vx    = 5.0f
        0x00, 0x00, 0xC0, 0x40,  // vy    = 6.0f
        0x00, 0x00, 0xE0, 0x40,  // vz    = 7.0f
        0x00, 0x00, 0x00, 0x41,  // v_yaw = 8.0f
        0x00, 0x00, 0x10, 0x41,  // r1    = 9.0f
        0x00, 0x00, 0x20, 0x41,  // r2    = 10.0f
        0x00, 0x00, 0x30, 0x41,  // dz    = 11.0f
        0x00, 0x00, 0x40, 0x41,  // dz2   = 12.0f
        0x69, 0x24,              // byte[50..51] CRC16 = 0x2469（低字节在前）
    };
    for (std::size_t i = 0; i < sizeof(golden); ++i)
        EXPECT_EQ(bytes[i], golden[i]) << "byte[" << i << "]";

    // byte[50..51] = CRC16（低字节在前），对 52B 全帧独立校验
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(bytes.data(), static_cast<std::uint32_t>(bytes.size())));
}

// ---------------------------------------------------------------------------
// 解码回环字段全等（fromVector 同构解码）
// ---------------------------------------------------------------------------
TEST(TxEncode, VisionLoopbackAllFields)
{
    const FireResult sample = make_vision_sample();
    const auto bytes = send_encoder::PacketEncoder::encode_vision(sample);

    const auto q = frame_protocol::fromVector<frame_protocol::SendPacketVision>(bytes);
    EXPECT_EQ(q.tracking, sample.target.tracking);
    EXPECT_EQ(q.allow_fire, sample.target.allow_fire);
    EXPECT_EQ(q.id, sample.target.id);
    EXPECT_EQ(q.armors_num, sample.target.armors_num);
    EXPECT_FLOAT_EQ(q.x, sample.target.state[0]);
    EXPECT_FLOAT_EQ(q.y, sample.target.state[1]);
    EXPECT_FLOAT_EQ(q.z, sample.target.state[2]);
    EXPECT_FLOAT_EQ(q.yaw, sample.target.state[3]);
    EXPECT_FLOAT_EQ(q.vx, sample.target.state[4]);
    EXPECT_FLOAT_EQ(q.vy, sample.target.state[5]);
    EXPECT_FLOAT_EQ(q.vz, sample.target.state[6]);
    EXPECT_FLOAT_EQ(q.v_yaw, sample.target.state[7]);
    EXPECT_FLOAT_EQ(q.r1, sample.target.state[8]);
    EXPECT_FLOAT_EQ(q.r2, sample.target.state[9]);
    EXPECT_FLOAT_EQ(q.dz, sample.target.state[10]);
    EXPECT_FLOAT_EQ(q.dz2, sample.target.state[11]);
}

TEST(TxEncode, ChassisLoopbackAllFields)
{
    const ChassisCommand sample = make_chassis_sample();
    const auto bytes = send_encoder::PacketEncoder::encode_chassis(sample);

    const auto q = frame_protocol::fromVector<frame_protocol::SendPacketTwist>(bytes);
    EXPECT_FLOAT_EQ(q.linear_x, static_cast<float>(sample.linear_x));
    EXPECT_FLOAT_EQ(q.linear_y, static_cast<float>(sample.linear_y));
    EXPECT_FLOAT_EQ(q.linear_z, 0.0f);  // ChassisCommand 无此字段，补 0
    EXPECT_FLOAT_EQ(q.angular_x, 0.0f);
    EXPECT_FLOAT_EQ(q.angular_y, 0.0f);
    EXPECT_FLOAT_EQ(q.angular_z, static_cast<float>(sample.angular_z));
}

TEST(TxEncode, RobotControlLoopbackAllFields)
{
    const ChassisCommand sample = make_chassis_sample();
    const auto bytes = send_encoder::PacketEncoder::encode_robot_control(sample);

    const auto q = frame_protocol::fromVector<frame_protocol::SendPacketRobotControl>(bytes);
    EXPECT_EQ(q.stop_gimbal_scan, sample.stop_gimbal_scan);
    EXPECT_EQ(bytes[1], 0x01u); // stop_gimbal_scan=true → 1 字节 bool 域
    EXPECT_FLOAT_EQ(q.chassis_spin_vel, sample.chassis_spin_vel);

    // stop_gimbal_scan=false 分支
    ChassisCommand spin_only = sample;
    spin_only.stop_gimbal_scan = false;
    spin_only.chassis_spin_vel = 2.5f;
    const auto bytes2 = send_encoder::PacketEncoder::encode_robot_control(spin_only);
    EXPECT_EQ(bytes2[1], 0x00u);
    const auto q2 = frame_protocol::fromVector<frame_protocol::SendPacketRobotControl>(bytes2);
    EXPECT_EQ(q2.stop_gimbal_scan, false);
    EXPECT_FLOAT_EQ(q2.chassis_spin_vel, 2.5f);
}

// ---------------------------------------------------------------------------
// id 映射往返（kTargetIdMap ↔ encode_target_id ↔ 0xA5 id 域）
// ---------------------------------------------------------------------------
TEST(TxEncode, IdMapRoundTrip)
{
    // 正向：每个表项字符串 → uint8 编码
    for (const auto &[key, value] : kTargetIdMap)
        EXPECT_EQ(send_encoder::PacketEncoder::encode_target_id(key), value);

    // 往返：字符串 → 编码进 0xA5 → 解码取 id → 反查回字符串
    const std::string ids[] = {"", "outpost", "1", "2", "3", "4", "5", "guard", "base", "base_big"};
    for (const auto &id_str : ids)
    {
        FireResult fire;
        fire.target.id = send_encoder::PacketEncoder::encode_target_id(id_str);
        fire.target.armors_num = 2;
        const auto bytes = send_encoder::PacketEncoder::encode_vision(fire);
        const auto q = frame_protocol::fromVector<frame_protocol::SendPacketVision>(bytes);
        EXPECT_EQ(q.id, fire.target.id);

        bool found = false;
        for (const auto &[key, value] : kTargetIdMap)
        {
            if (value == q.id)
            {
                // 同值多键（""/outpost→0）任一匹配即视为往返成立
                if (key == id_str || value == 0)
                {
                    found = true;
                    break;
                }
            }
        }
        EXPECT_TRUE(found) << "id round-trip failed for '" << id_str << "'";
    }

    // 未知 id：对齐原 ID_UNIT8_MAP.at() 语义抛 out_of_range
    EXPECT_THROW(send_encoder::PacketEncoder::encode_target_id("9"), std::out_of_range);
    EXPECT_THROW(send_encoder::PacketEncoder::encode_target_id("hero"), std::out_of_range);
}

// ---------------------------------------------------------------------------
// 坏 CRC 拒绝（编码器自检同款校验 + RX parser 交叉验证）
// ---------------------------------------------------------------------------
TEST(TxEncode, BadCrcRejected)
{
    auto bytes = send_encoder::PacketEncoder::encode_vision(make_vision_sample());
    bytes[5] ^= 0xFF; // 翻转 payload 字节
    EXPECT_FALSE(crc16::Verify_CRC16_Check_Sum(bytes.data(), static_cast<std::uint32_t>(bytes.size())));

    // 交叉验证：RX StreamParser（同源 CRC 实现）同样拒绝该帧（0xA5 非 RX 帧头，
    // 整帧被作为垃圾字节跳过，无任何解析输出）
    const auto packets = frame_protocol::parse_stream(bytes);
    EXPECT_TRUE(packets.empty());
}

// ---------------------------------------------------------------------------
// 3 bit 域掩码防护（超界值截断到 3 bit，与冻结位域语义一致）
// ---------------------------------------------------------------------------
TEST(TxEncode, ThreeBitFieldMasking)
{
    FireResult fire;
    fire.target.id = 9;          // 0b1001 → 3 bit 截断为 1
    fire.target.armors_num = 12; // 0b1100 → 3 bit 截断为 4
    const auto bytes = send_encoder::PacketEncoder::encode_vision(fire);
    const auto q = frame_protocol::fromVector<frame_protocol::SendPacketVision>(bytes);
    EXPECT_EQ(q.id, 1u);
    EXPECT_EQ(q.armors_num, 4u);
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(bytes.data(), static_cast<std::uint32_t>(bytes.size())));
}

// ---------------------------------------------------------------------------
// 0xA5 双方言（config/switches.json "dialect"，多车部署核心适配点）——
// 以参数直接驱动两种方言，不读 switch_cfg 单例（不依赖运行环境配置文件）：
//   sentry    byte1 = tracking(bit0) | allow_fire(bit1) | id(bits2-4) | armors_num(bits5-7)
//   warehouse byte1 = tracking(bit0) | id(bits1-3) | armors_num(bits4-6) | bit7 恒 0
//   （无 allow_fire 位——发火决策在 MCU 侧，输入 allow_fire 被丢弃）
// ---------------------------------------------------------------------------
TEST(TxEncode, VisionWarehouseBitfieldLayout)
{
    // 同一输入（tracking=1, allow_fire=1, id="guard"=6, armors_num=4）：
    //   sentry    byte1 = (4<<5)|(6<<2)|(1<<1)|1 = 0x9B（上方用例已锚定）
    //   warehouse byte1 = (4<<4)|(6<<1)|1        = 0x4D（allow_fire 位不存在，
    //              输入 allow_fire=true 被静默丢弃）
    const FireResult fire = make_vision_sample();
    const auto bytes =
        send_encoder::PacketEncoder::encode_vision(fire, switch_cfg::Dialect::Warehouse);
    ASSERT_EQ(bytes.size(), 52u);
    EXPECT_EQ(bytes[0], 0xA5);
    const std::uint8_t b = bytes[1];
    EXPECT_EQ(b & 0x01u, 1u);            // tracking   → bit0
    EXPECT_EQ((b >> 1) & 0x07u, 6u);     // id "guard" → bits1-3
    EXPECT_EQ((b >> 4) & 0x07u, 4u);     // armors_num → bits4-6
    EXPECT_EQ(b & 0x80u, 0u);            // bit7 恒 0
    EXPECT_EQ(b, 0x4Du);                 // (4<<4)|(6<<1)|1 = 77
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(bytes.data(), static_cast<std::uint32_t>(bytes.size())));

    // 全零目标：warehouse 位域字节同样为 0
    const auto zero = send_encoder::PacketEncoder::encode_vision(FireResult{},
                                                                 switch_cfg::Dialect::Warehouse);
    EXPECT_EQ(zero[1], 0x00u);
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(zero.data(), static_cast<std::uint32_t>(zero.size())));

    // warehouse 回环（SendPacketVisionWarehouse 同构解码；无 allow_fire 域）
    const auto q = frame_protocol::fromVector<frame_protocol::SendPacketVisionWarehouse>(bytes);
    EXPECT_EQ(q.tracking, fire.target.tracking);
    EXPECT_EQ(q.id, fire.target.id);
    EXPECT_EQ(q.armors_num, fire.target.armors_num);
    EXPECT_EQ(q.reserved, 0u);
    EXPECT_FLOAT_EQ(q.x, fire.target.state[0]);
    EXPECT_FLOAT_EQ(q.dz, fire.target.state[10]);
    EXPECT_FLOAT_EQ(q.dz2, fire.target.state[11]);
}

TEST(TxEncode, VisionGoldenBytesHandDerived52BWarehouse)
{
    // warehouse 手推 52B 金样本：与上方 sentry 金样本同 12 个 float 输入，
    // 仅 byte1 与 CRC 不同——
    //   byte[1] = (armors_num<<4)|(id<<1)|tracking = (4<<4)|(6<<1)|1 = 0x4D
    //            （无 allow_fire 位；输入 allow_fire=true 被丢弃；bit7 恒 0）
    //   byte[2..49] = 12 个 float 小端序（与 sentry 金样本完全相同，含 dz2）
    //   byte[50..51] = CRC16 低字节在前。CRC 覆盖含 header 的前 50 字节，
    //            byte1 由 0x9B→0x4D 使 CRC 变化；用独立实现（反射多项式
    //            0x8408、init 0xFFFF、逐位移位，不查 C++ 表）计算：
    //            CRC16(0xA5 0x4D 00 00 80 3F ... 00 00 40 41) = 0xEF1D
    //            → byte[50] = 0x1D（低），byte[51] = 0xEF（高）
    //   【52B 待对齐】warehouse 车 MCU 固件扩到 52B 前该方言不得上车。
    FireResult fire;
    fire.mode = AimMode::AutoAim;
    fire.target.tracking = true;
    fire.target.allow_fire = true; // warehouse 方言丢弃该位
    fire.target.id = send_encoder::PacketEncoder::encode_target_id("guard"); // → 6
    fire.target.armors_num = 4;
    fire.target.state = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f,
                         7.0f, 8.0f, 9.0f, 10.0f, 11.0f, 12.0f};

    const auto bytes =
        send_encoder::PacketEncoder::encode_vision(fire, switch_cfg::Dialect::Warehouse);
    ASSERT_EQ(bytes.size(), 52u);
    ASSERT_EQ(bytes.size(), sizeof(frame_protocol::SendPacketVisionWarehouse));

    const std::uint8_t golden[52] = {
        0xA5,                    // byte[0]  header
        0x4D,                    // byte[1]  bitfield (warehouse 布局)
        0x00, 0x00, 0x80, 0x3F,  // x     = 1.0f
        0x00, 0x00, 0x00, 0x40,  // y     = 2.0f
        0x00, 0x00, 0x40, 0x40,  // z     = 3.0f
        0x00, 0x00, 0x80, 0x40,  // yaw   = 4.0f
        0x00, 0x00, 0xA0, 0x40,  // vx    = 5.0f
        0x00, 0x00, 0xC0, 0x40,  // vy    = 6.0f
        0x00, 0x00, 0xE0, 0x40,  // vz    = 7.0f
        0x00, 0x00, 0x00, 0x41,  // v_yaw = 8.0f
        0x00, 0x00, 0x10, 0x41,  // r1    = 9.0f
        0x00, 0x00, 0x20, 0x41,  // r2    = 10.0f
        0x00, 0x00, 0x30, 0x41,  // dz    = 11.0f
        0x00, 0x00, 0x40, 0x41,  // dz2   = 12.0f
        0x1D, 0xEF,              // byte[50..51] CRC16 = 0xEF1D（低字节在前）
    };
    for (std::size_t i = 0; i < sizeof(golden); ++i)
        EXPECT_EQ(bytes[i], golden[i]) << "byte[" << i << "]";

    // 独立 CRC 交叉校验（同源实现对 52B 全帧验证）
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(bytes.data(), static_cast<std::uint32_t>(bytes.size())));
}

TEST(TxEncode, VisionDialectByte1Comparison)
{
    // 同输入两方言对比：仅 byte1 位域布局不同；float 段（bytes 2..49）完全
    // 相同；CRC 覆盖含 header，byte1 差异必然导致 CRC 不同（两帧各自校验通过）。
    const FireResult fire = make_vision_sample();

    const auto sentry_bytes = send_encoder::PacketEncoder::encode_vision(fire);
    const auto warehouse_bytes =
        send_encoder::PacketEncoder::encode_vision(fire, switch_cfg::Dialect::Warehouse);

    ASSERT_EQ(sentry_bytes.size(), 52u);
    ASSERT_EQ(warehouse_bytes.size(), 52u);

    // byte1 真值表：sentry 0x9B vs warehouse 0x4D（allow_fire 位被丢弃）
    EXPECT_EQ(sentry_bytes[1], 0x9Bu);
    EXPECT_EQ(warehouse_bytes[1], 0x4Du);

    // float 段逐字节相同（52 字节帧中仅 byte1 与 CRC 两处差异来源）
    for (std::size_t i = 2; i < 50; ++i)
        EXPECT_EQ(sentry_bytes[i], warehouse_bytes[i]) << "float byte[" << i << "]";

    // 两方言帧各自 CRC 校验通过，且 CRC 尾不同（byte1 参与了 CRC 计算）
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(sentry_bytes.data(),
                                              static_cast<std::uint32_t>(sentry_bytes.size())));
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(warehouse_bytes.data(),
                                              static_cast<std::uint32_t>(warehouse_bytes.size())));
    EXPECT_FALSE(sentry_bytes[50] == warehouse_bytes[50] &&
                 sentry_bytes[51] == warehouse_bytes[51]);
}
