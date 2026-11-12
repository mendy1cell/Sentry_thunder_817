// T6 0xA6 内存级回环（integrate-power-rune）：
//   power_rune::RuneSendData 样例 → fire_control::make_power_rune_cmd →
//   PacketEncoder::encode_rune → frame_protocol::SendPacketRune 解码回环，
//   逐字段断言 + CRC16 同源校验。模式 = tests/tx_encode_test.cpp（本仓库无
//   pty harness，纯内存回环）；0xA6 布局只读消费（packet.hpp static_assert
//   sizeof==24 冻结，编码器零改动）。
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "fire_control/power_rune_cmd.hpp"
#include "packet_encoder.hpp"
#include "protocol/crc.hpp"
#include "protocol/packet.hpp"
#include "type/ECSData.hpp"
#include "type/FireResult.hpp"

namespace {

power_rune::RuneSendData make_rune_send_sample()
{
    power_rune::RuneSendData send{};
    send.yaw = 0.30f;
    send.pitch = -0.08f;
    send.is_find_buff = 1;
    send.mode = 2; // small_buff（上游 RuneSendData.mode 语义，映射不消费）
    send.is_enable_fire = 1;
    return send;
}

ECSData make_rune_ecs_sample()
{
    ECSData ecs{};
    ecs.enemy_color = MyColor::Red;
    ecs.mode = AimMode::SmallRune;
    ecs.is_start = true;
    ecs.is_ready = true;
    ecs.yaw = 0.25;
    ecs.pitch = -0.05;
    ecs.roll = 0.0;
    return ecs;
}

FireResult make_rune_fire(const power_rune::RuneSendData &send, const ECSData &ecs,
                          bool has_ecs)
{
    FireResult fire;
    fire.mode = AimMode::SmallRune;
    fire.is_find_buff = send.is_find_buff != 0;
    fire.rune_cmd = fire_control::make_power_rune_cmd(send, ecs, has_ecs);
    return fire;
}

} // namespace

// ---------------------------------------------------------------------------
// 主样例：映射语义值 + 0xA6 帧头/长度 + 全字段解码回环
// ---------------------------------------------------------------------------
TEST(RunePowerLoopback, SampleAllFieldsMatchMapping)
{
    const auto send = make_rune_send_sample();
    const auto ecs = make_rune_ecs_sample();
    const FireResult fire = make_rune_fire(send, ecs, true);

    // 映射语义断言（角度制；RuneSendData.yaw/pitch 为 float → 1e-3 deg 容差）
    EXPECT_NEAR(fire.rune_cmd.yaw, 0.30 * 180.0 / M_PI, 1e-3);
    EXPECT_NEAR(fire.rune_cmd.pitch, -0.08 * 180.0 / M_PI, 1e-3);
    EXPECT_NEAR(fire.rune_cmd.yaw_diff, (0.30 - 0.25) * 180.0 / M_PI, 1e-3);
    EXPECT_NEAR(fire.rune_cmd.pitch_diff, (-0.08 - 0.05) * 180.0 / M_PI, 1e-3);
    EXPECT_DOUBLE_EQ(fire.rune_cmd.distance, -1.0);
    EXPECT_TRUE(fire.rune_cmd.fire_advice); // is_enable_fire && is_find_buff && is_ready

    const auto bytes = send_encoder::PacketEncoder::encode_rune(fire);
    EXPECT_EQ(bytes.size(), 24u);
    EXPECT_EQ(bytes.size(), sizeof(frame_protocol::SendPacketRune));
    EXPECT_EQ(bytes[0], 0xA6);

    const auto q = frame_protocol::fromVector<frame_protocol::SendPacketRune>(bytes);
    EXPECT_FLOAT_EQ(q.yaw, static_cast<float>(fire.rune_cmd.yaw));
    EXPECT_FLOAT_EQ(q.pitch, static_cast<float>(fire.rune_cmd.pitch));
    EXPECT_FLOAT_EQ(q.yaw_diff, static_cast<float>(fire.rune_cmd.yaw_diff));
    EXPECT_FLOAT_EQ(q.pitch_diff, static_cast<float>(fire.rune_cmd.pitch_diff));
    EXPECT_FLOAT_EQ(q.distance, -1.0f);
    EXPECT_EQ(q.fire_advice, true);
}

// ---------------------------------------------------------------------------
// is_find_buff=0 拒绝分支：全零 + distance=-1 哨兵 + fire_advice=false
// ---------------------------------------------------------------------------
TEST(RunePowerLoopback, NotFindBuffZeroFillPlusSentinel)
{
    auto send = make_rune_send_sample();
    send.is_find_buff = 0; // 防护门：角度有限也拒绝
    const FireResult fire = make_rune_fire(send, make_rune_ecs_sample(), true);

    EXPECT_DOUBLE_EQ(fire.rune_cmd.yaw, 0.0);
    EXPECT_DOUBLE_EQ(fire.rune_cmd.pitch, 0.0);
    EXPECT_DOUBLE_EQ(fire.rune_cmd.yaw_diff, 0.0);
    EXPECT_DOUBLE_EQ(fire.rune_cmd.pitch_diff, 0.0);
    EXPECT_DOUBLE_EQ(fire.rune_cmd.distance, -1.0);
    EXPECT_FALSE(fire.rune_cmd.fire_advice);

    const auto bytes = send_encoder::PacketEncoder::encode_rune(fire);
    EXPECT_EQ(bytes.size(), 24u);
    EXPECT_EQ(bytes[0], 0xA6);
    const auto q = frame_protocol::fromVector<frame_protocol::SendPacketRune>(bytes);
    EXPECT_FLOAT_EQ(q.yaw, 0.0f);
    EXPECT_FLOAT_EQ(q.pitch, 0.0f);
    EXPECT_FLOAT_EQ(q.yaw_diff, 0.0f);
    EXPECT_FLOAT_EQ(q.pitch_diff, 0.0f);
    EXPECT_FLOAT_EQ(q.distance, -1.0f);
    EXPECT_EQ(q.fire_advice, false);
}

// ---------------------------------------------------------------------------
// CRC16 同源校验：发现/拒绝两路径编码帧均通过，坏字节帧被拒
// ---------------------------------------------------------------------------
TEST(RunePowerLoopback, Crc16VerifiedOverEncodedVector)
{
    const FireResult fire = make_rune_fire(make_rune_send_sample(), make_rune_ecs_sample(), true);
    const auto bytes = send_encoder::PacketEncoder::encode_rune(fire);
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(bytes.data(),
                                              static_cast<std::uint32_t>(bytes.size())));

    auto send = make_rune_send_sample();
    send.is_find_buff = 0;
    const FireResult fire0 = make_rune_fire(send, make_rune_ecs_sample(), true);
    const auto bytes0 = send_encoder::PacketEncoder::encode_rune(fire0);
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(bytes0.data(),
                                              static_cast<std::uint32_t>(bytes0.size())));

    auto corrupted = bytes;
    corrupted[5] ^= 0xFF;
    EXPECT_FALSE(crc16::Verify_CRC16_Check_Sum(corrupted.data(),
                                               static_cast<std::uint32_t>(corrupted.size())));
}

// ---------------------------------------------------------------------------
// fire 门独立性：is_enable_fire=0 / is_ready=false 只关火控位，角度照常映射
// ---------------------------------------------------------------------------
TEST(RunePowerLoopback, FireAdviceGateIndependentOfAngles)
{
    auto send = make_rune_send_sample();
    send.is_enable_fire = 0;
    const FireResult fire = make_rune_fire(send, make_rune_ecs_sample(), true);
    EXPECT_NEAR(fire.rune_cmd.yaw, 0.30 * 180.0 / M_PI, 1e-3);
    EXPECT_NEAR(fire.rune_cmd.pitch, -0.08 * 180.0 / M_PI, 1e-3);
    EXPECT_FALSE(fire.rune_cmd.fire_advice);

    auto ecs = make_rune_ecs_sample();
    ecs.is_ready = false; // is_ready 门（上游 RunePlannerControl.cpp:92-93）
    const FireResult fire2 = make_rune_fire(make_rune_send_sample(), ecs, true);
    EXPECT_NEAR(fire2.rune_cmd.yaw, 0.30 * 180.0 / M_PI, 1e-3);
    EXPECT_FALSE(fire2.rune_cmd.fire_advice);
}
