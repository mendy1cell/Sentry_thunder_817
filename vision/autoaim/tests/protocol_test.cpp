// T1 协议与数据契约测试：
//   1) 9 种冻结包 sizeof 断言
//   2) 每包构造 → 序列化(toVector) → CRC → 解析(fromVector / parse_stream) → 字段全等往返
//   3) CRC16 已知应答向量 + 坏 CRC 拒绝
//   4) 半帧 / 粘包 / 帧间垃圾字节重同步
//   5) 新类型实例化 + 全字段赋值冒烟
#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <vector>

#include "protocol/packet.hpp"
#include "protocol/crc.hpp"
#include "protocol/parser.hpp"

#include "type/ECSData.hpp"
#include "type/TrackResult.hpp"
#include "type/FireResult.hpp"
#include "type/ControlSignal.hpp"
#include "type/GimbalState.hpp"
#include "type/RefereeData.hpp"
#include "type/ChassisCommand.hpp"
#include "time/time.hpp"

namespace {

// 构造 → 序列化（checksum 清零 → toVector → Append CRC）
template <typename T>
std::vector<uint8_t> encode(const T & packet)
{
    T p = packet;
    p.checksum = 0;
    std::vector<uint8_t> bytes = frame_protocol::toVector(p);
    crc16::Append_CRC16_Check_Sum(bytes.data(), static_cast<uint32_t>(bytes.size()));
    return bytes;
}

} // namespace

// ---------------------------------------------------------------------------
// 1) sizeof 断言
// ---------------------------------------------------------------------------
TEST(PacketSize, AllNineFrozenSizes)
{
    EXPECT_EQ(sizeof(frame_protocol::ReceivePacketVision), 28u);
    EXPECT_EQ(sizeof(frame_protocol::ReceivePacketGimbalState), 24u);
    EXPECT_EQ(sizeof(frame_protocol::ReceivePacketAllRobotHP), 35u);
    EXPECT_EQ(sizeof(frame_protocol::ReceivePacketGameStatus), 6u);
    EXPECT_EQ(sizeof(frame_protocol::ReceivePacketRobotStatus), 10u);
    EXPECT_EQ(sizeof(frame_protocol::SendPacketVision), 52u);
    EXPECT_EQ(sizeof(frame_protocol::SendPacketTwist), 27u);
    EXPECT_EQ(sizeof(frame_protocol::SendPacketRune), 24u);
    EXPECT_EQ(sizeof(frame_protocol::SendPacketRobotControl), 8u);
}

// ---------------------------------------------------------------------------
// 2) CRC16 已知应答向量（反射 0x8408, init 0xFFFF, 无最终异或）
// ---------------------------------------------------------------------------
TEST(Crc16, KnownAnswerVector)
{
    // CRC16(反射 0x8408, init 0xFFFF, 无最终异或) of "123456789" == 0x6F91
    // checksum 低字节在前: 0x91, 0x6F（经 Verify 校验验证算法与已知向量一致）
    const uint8_t buf[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9', 0x91, 0x6F};
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(buf, sizeof(buf)));

    uint8_t bad[sizeof(buf)];
    std::memcpy(bad, buf, sizeof(buf));
    bad[0] ^= 0xFF;
    EXPECT_FALSE(crc16::Verify_CRC16_Check_Sum(bad, sizeof(bad)));
}

TEST(Crc16, AppendThenVerifyRoundtrip)
{
    std::vector<uint8_t> buf = {0x5A, 0x00, 0x01, 0x02, 0x03, 0x04};
    buf.resize(sizeof(frame_protocol::ReceivePacketGameStatus)); // 6 字节
    crc16::Append_CRC16_Check_Sum(buf.data(), static_cast<uint32_t>(buf.size()));
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(buf.data(), static_cast<uint32_t>(buf.size())));
}

TEST(Crc16, BadCrcRejected)
{
    std::vector<uint8_t> buf = {0x5C, 0x02, 0x34, 0x12};
    buf.resize(sizeof(frame_protocol::ReceivePacketGameStatus)); // 6 字节
    crc16::Append_CRC16_Check_Sum(buf.data(), static_cast<uint32_t>(buf.size()));
    buf[2] ^= 0xFF; // 翻转 payload 字节
    EXPECT_FALSE(crc16::Verify_CRC16_Check_Sum(buf.data(), static_cast<uint32_t>(buf.size())));
}

// ---------------------------------------------------------------------------
// 3) 每包往返（RX 5 包经 parse_stream，TX 4 包经 fromVector 直往返）
// ---------------------------------------------------------------------------
TEST(RoundTrip, ReceivePacketVision)
{
    frame_protocol::ReceivePacketVision p;
    p.detect_color = 1;
    p.reset_tracker = 1;
    p.rune_enable = 0;
    p.roll = 1.0f;
    p.pitch = -2.0f;
    p.yaw = 3.5f;
    p.aim_x = 4.25f;
    p.aim_y = 5.125f;
    p.aim_z = 6.0625f;

    const auto bytes = encode(p);
    ASSERT_EQ(bytes.size(), sizeof(frame_protocol::ReceivePacketVision));
    const auto packets = frame_protocol::parse_stream(bytes);
    ASSERT_EQ(packets.size(), 1u);

    const auto * q = std::get_if<frame_protocol::ReceivePacketVision>(&packets[0]);
    ASSERT_NE(q, nullptr);
    EXPECT_EQ(q->detect_color, 1u);
    EXPECT_EQ(q->reset_tracker, true);
    EXPECT_EQ(q->rune_enable, false);
    EXPECT_FLOAT_EQ(q->roll, 1.0f);
    EXPECT_FLOAT_EQ(q->pitch, -2.0f);
    EXPECT_FLOAT_EQ(q->yaw, 3.5f);
    EXPECT_FLOAT_EQ(q->aim_x, 4.25f);
    EXPECT_FLOAT_EQ(q->aim_y, 5.125f);
    EXPECT_FLOAT_EQ(q->aim_z, 6.0625f);
}

TEST(RoundTrip, ReceivePacketGimbalState)
{
    frame_protocol::ReceivePacketGimbalState p;
    p.small_yaw_ready = 1;
    p.roll = 0.1f;
    p.pitch = 0.2f;
    p.small_yaw_abs = 0.3f;
    p.big_yaw_abs = 0.4f;
    p.small_yaw_rel = -0.5f;

    const auto bytes = encode(p);
    const auto packets = frame_protocol::parse_stream(bytes);
    ASSERT_EQ(packets.size(), 1u);

    const auto * q = std::get_if<frame_protocol::ReceivePacketGimbalState>(&packets[0]);
    ASSERT_NE(q, nullptr);
    EXPECT_EQ(q->small_yaw_ready, true);
    EXPECT_FLOAT_EQ(q->roll, 0.1f);
    EXPECT_FLOAT_EQ(q->pitch, 0.2f);
    EXPECT_FLOAT_EQ(q->small_yaw_abs, 0.3f);
    EXPECT_FLOAT_EQ(q->big_yaw_abs, 0.4f);
    EXPECT_FLOAT_EQ(q->small_yaw_rel, -0.5f);
}

TEST(RoundTrip, ReceivePacketAllRobotHP)
{
    frame_protocol::ReceivePacketAllRobotHP p;
    p.red_1_robot_hp = 100;
    p.red_2_robot_hp = 200;
    p.red_outpost_hp = 300;
    p.red_base_hp = 400;
    p.blue_1_robot_hp = 500;
    p.blue_base_hp = 600;

    const auto bytes = encode(p);
    const auto packets = frame_protocol::parse_stream(bytes);
    ASSERT_EQ(packets.size(), 1u);

    const auto * q = std::get_if<frame_protocol::ReceivePacketAllRobotHP>(&packets[0]);
    ASSERT_NE(q, nullptr);
    EXPECT_EQ(q->red_1_robot_hp, 100u);
    EXPECT_EQ(q->red_2_robot_hp, 200u);
    EXPECT_EQ(q->red_outpost_hp, 300u);
    EXPECT_EQ(q->red_base_hp, 400u);
    EXPECT_EQ(q->blue_1_robot_hp, 500u);
    EXPECT_EQ(q->blue_base_hp, 600u);
}

TEST(RoundTrip, ReceivePacketGameStatus)
{
    frame_protocol::ReceivePacketGameStatus p;
    p.game_progress = 3;
    p.stage_remain_time = 120;

    const auto bytes = encode(p);
    const auto packets = frame_protocol::parse_stream(bytes);
    ASSERT_EQ(packets.size(), 1u);

    const auto * q = std::get_if<frame_protocol::ReceivePacketGameStatus>(&packets[0]);
    ASSERT_NE(q, nullptr);
    EXPECT_EQ(q->game_progress, 3u);
    EXPECT_EQ(q->stage_remain_time, 120u);
}

TEST(RoundTrip, ReceivePacketRobotStatus)
{
    frame_protocol::ReceivePacketRobotStatus p;
    p.robot_id = 107;
    p.current_hp = 550;
    p.shooter_heat = 320;
    p.team_color = true;
    p.is_attacked = true;

    const auto bytes = encode(p);
    const auto packets = frame_protocol::parse_stream(bytes);
    ASSERT_EQ(packets.size(), 1u);

    const auto * q = std::get_if<frame_protocol::ReceivePacketRobotStatus>(&packets[0]);
    ASSERT_NE(q, nullptr);
    EXPECT_EQ(q->robot_id, 107u);
    EXPECT_EQ(q->current_hp, 550u);
    EXPECT_EQ(q->shooter_heat, 320u);
    EXPECT_EQ(q->team_color, true);
    EXPECT_EQ(q->is_attacked, true);
}

TEST(RoundTrip, SendPacketVision)
{
    frame_protocol::SendPacketVision p;
    p.tracking = 1;
    p.allow_fire = 1;
    p.id = 6;          // guard
    p.armors_num = 3;
    p.x = 1.0f; p.y = 2.0f; p.z = 3.0f; p.yaw = 4.0f;
    p.vx = 5.0f; p.vy = 6.0f; p.vz = 7.0f; p.v_yaw = 8.0f;
    p.r1 = 9.0f; p.r2 = 10.0f; p.dz = 11.0f;

    const auto bytes = encode(p);
    ASSERT_EQ(bytes.size(), sizeof(frame_protocol::SendPacketVision));
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(bytes.data(), static_cast<uint32_t>(bytes.size())));

    const auto q = frame_protocol::fromVector<frame_protocol::SendPacketVision>(bytes);
    EXPECT_EQ(q.tracking, true);
    EXPECT_EQ(q.allow_fire, true);
    EXPECT_EQ(q.id, 6u);
    EXPECT_EQ(q.armors_num, 3u);
    EXPECT_FLOAT_EQ(q.x, 1.0f);
    EXPECT_FLOAT_EQ(q.y, 2.0f);
    EXPECT_FLOAT_EQ(q.z, 3.0f);
    EXPECT_FLOAT_EQ(q.yaw, 4.0f);
    EXPECT_FLOAT_EQ(q.vx, 5.0f);
    EXPECT_FLOAT_EQ(q.vy, 6.0f);
    EXPECT_FLOAT_EQ(q.vz, 7.0f);
    EXPECT_FLOAT_EQ(q.v_yaw, 8.0f);
    EXPECT_FLOAT_EQ(q.r1, 9.0f);
    EXPECT_FLOAT_EQ(q.r2, 10.0f);
    EXPECT_FLOAT_EQ(q.dz, 11.0f);
}

TEST(RoundTrip, SendPacketTwist)
{
    frame_protocol::SendPacketTwist p;
    p.linear_x = 0.5f; p.linear_y = 0.25f; p.linear_z = 0.0f;
    p.angular_x = 0.0f; p.angular_y = 0.0f; p.angular_z = -1.5f;

    const auto bytes = encode(p);
    ASSERT_EQ(bytes.size(), sizeof(frame_protocol::SendPacketTwist));
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(bytes.data(), static_cast<uint32_t>(bytes.size())));

    const auto q = frame_protocol::fromVector<frame_protocol::SendPacketTwist>(bytes);
    EXPECT_FLOAT_EQ(q.linear_x, 0.5f);
    EXPECT_FLOAT_EQ(q.linear_y, 0.25f);
    EXPECT_FLOAT_EQ(q.linear_z, 0.0f);
    EXPECT_FLOAT_EQ(q.angular_z, -1.5f);
}

TEST(RoundTrip, SendPacketRune)
{
    frame_protocol::SendPacketRune p;
    p.yaw = 0.1f; p.pitch = 0.2f; p.yaw_diff = 0.3f; p.pitch_diff = 0.4f;
    p.distance = 5.5f; p.fire_advice = true;

    const auto bytes = encode(p);
    ASSERT_EQ(bytes.size(), sizeof(frame_protocol::SendPacketRune));
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(bytes.data(), static_cast<uint32_t>(bytes.size())));

    const auto q = frame_protocol::fromVector<frame_protocol::SendPacketRune>(bytes);
    EXPECT_FLOAT_EQ(q.yaw, 0.1f);
    EXPECT_FLOAT_EQ(q.pitch, 0.2f);
    EXPECT_FLOAT_EQ(q.yaw_diff, 0.3f);
    EXPECT_FLOAT_EQ(q.pitch_diff, 0.4f);
    EXPECT_FLOAT_EQ(q.distance, 5.5f);
    EXPECT_EQ(q.fire_advice, true);
}

TEST(RoundTrip, SendPacketRobotControl)
{
    frame_protocol::SendPacketRobotControl p;
    p.stop_gimbal_scan = true;
    p.chassis_spin_vel = -3.25f;

    const auto bytes = encode(p);
    ASSERT_EQ(bytes.size(), sizeof(frame_protocol::SendPacketRobotControl));
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(bytes.data(), static_cast<uint32_t>(bytes.size())));

    const auto q = frame_protocol::fromVector<frame_protocol::SendPacketRobotControl>(bytes);
    EXPECT_EQ(q.stop_gimbal_scan, true);
    EXPECT_FLOAT_EQ(q.chassis_spin_vel, -3.25f);
}

// ---------------------------------------------------------------------------
// 4) 半帧 / 粘包 / 垃圾字节重同步 / 坏 CRC 丢弃
// ---------------------------------------------------------------------------
TEST(Parser, HalfFrameThenRest)
{
    frame_protocol::ReceivePacketGameStatus p;
    p.game_progress = 5;
    p.stage_remain_time = 99;
    const auto bytes = encode(p);

    frame_protocol::StreamParser parser;
    // 先喂半帧（3 字节），应无输出
    auto first = parser.feed(std::vector<uint8_t>(bytes.begin(), bytes.begin() + 3));
    EXPECT_TRUE(first.empty());

    // 再喂剩余，应产出 1 帧
    auto second = parser.feed(std::vector<uint8_t>(bytes.begin() + 3, bytes.end()));
    ASSERT_EQ(second.size(), 1u);
    const auto * q = std::get_if<frame_protocol::ReceivePacketGameStatus>(&second[0]);
    ASSERT_NE(q, nullptr);
    EXPECT_EQ(q->game_progress, 5u);
    EXPECT_EQ(q->stage_remain_time, 99u);
}

TEST(Parser, StickyFrames)
{
    frame_protocol::ReceivePacketGameStatus p1;
    p1.game_progress = 1;
    p1.stage_remain_time = 10;
    frame_protocol::ReceivePacketGameStatus p2;
    p2.game_progress = 2;
    p2.stage_remain_time = 20;

    std::vector<uint8_t> stream = encode(p1);
    const auto b2 = encode(p2);
    stream.insert(stream.end(), b2.begin(), b2.end());

    const auto packets = frame_protocol::parse_stream(stream);
    ASSERT_EQ(packets.size(), 2u);
    const auto * q1 = std::get_if<frame_protocol::ReceivePacketGameStatus>(&packets[0]);
    const auto * q2 = std::get_if<frame_protocol::ReceivePacketGameStatus>(&packets[1]);
    ASSERT_NE(q1, nullptr);
    ASSERT_NE(q2, nullptr);
    EXPECT_EQ(q1->game_progress, 1u);
    EXPECT_EQ(q2->game_progress, 2u);
}

TEST(Parser, GarbageResync)
{
    frame_protocol::ReceivePacketGameStatus p;
    p.game_progress = 7;
    p.stage_remain_time = 70;
    const auto frame = encode(p);

    // 垃圾字节 + 帧 + 垃圾字节 + 帧
    std::vector<uint8_t> stream = {0x00, 0xFF, 0x13, 0x37};
    stream.insert(stream.end(), frame.begin(), frame.end());
    stream.push_back(0xAA);
    stream.push_back(0xBB);
    stream.insert(stream.end(), frame.begin(), frame.end());

    const auto packets = frame_protocol::parse_stream(stream);
    ASSERT_EQ(packets.size(), 2u);
    for (const auto & packet : packets) {
        const auto * q = std::get_if<frame_protocol::ReceivePacketGameStatus>(&packet);
        ASSERT_NE(q, nullptr);
        EXPECT_EQ(q->game_progress, 7u);
        EXPECT_EQ(q->stage_remain_time, 70u);
    }
}

TEST(Parser, BadCrcFrameDropped)
{
    // 坏 CRC 帧（合法帧头 + 翻转 payload 首字节）→ 应被整帧丢弃，无输出
    frame_protocol::ReceivePacketGameStatus bad;
    bad.game_progress = 4;       // 0x04 非帧头
    bad.stage_remain_time = 300; // 0x012C 低字节 0x2C 高 0x01 均非帧头
    auto bad_frame = encode(bad);
    bad_frame[1] ^= 0xFF;

    const auto packets = frame_protocol::parse_stream(bad_frame);
    EXPECT_TRUE(packets.empty());
}

// ---------------------------------------------------------------------------
// 5) 新类型实例化 + 全字段赋值冒烟
// ---------------------------------------------------------------------------
TEST(TypeSmoke, ECSDataTimestamp)
{
    ECSData ecs;
    ecs.enemy_color = MyColor::Blue;
    ecs.mode = AimMode::SmallRune;
    ecs.is_start = true;
    ecs.is_ready = true;
    ecs.yaw = 1.0;
    ecs.pitch = 2.0;
    ecs.roll = 3.0;
    ecs.timestamp = timetool::now();
    EXPECT_TRUE(ecs.timestamp.time_since_epoch().count() > 0);
}

TEST(TypeSmoke, TrackResultAndRuneResult)
{
    RuneResult rune;
    rune.state = Eigen::Matrix<double, 4, 1>(1.0, 2.0, 3.0, 4.0);
    rune.is_big = true;
    rune.is_tracking = true;

    Aim aim;
    aim.armor_state = Eigen::Vector<double, 9>::Zero();
    aim.armor_class = 1;
    aim.another_R = 0.26;
    aim.delta_y = 0.01;
    aim.another_dz = 0.02;

    TrackResult tr;
    tr.timestamp = timetool::now();
    tr.mode = AimMode::AutoAim;
    tr.aims.push_back(aim);
    tr.armors_num = 1;
    tr.target_id = "2";
    tr.tracking = true;
    tr.rune = rune;

    EXPECT_EQ(tr.armors_num, 1);
    EXPECT_EQ(tr.target_id, "2");
    EXPECT_EQ(tr.tracking, true);
    EXPECT_EQ(tr.rune.is_big, true);
    EXPECT_DOUBLE_EQ(tr.aims[0].another_dz, 0.02);
}

TEST(TypeSmoke, FireResultSubstructures)
{
    FireResult fr;
    fr.mode = AimMode::AutoAim;
    fr.target.tracking = true;
    fr.target.allow_fire = true;
    fr.target.id = 6;
    fr.target.armors_num = 3;
    fr.target.state = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f, 9.0f, 10.0f, 11.0f, 12.0f};

    fr.rune_cmd.yaw = 0.1;
    fr.rune_cmd.pitch = 0.2;
    fr.rune_cmd.yaw_diff = 0.3;
    fr.rune_cmd.pitch_diff = 0.4;
    fr.rune_cmd.distance = 5.5;
    fr.rune_cmd.fire_advice = true;

    fr.selection = FireResult::SelectionSource::Rear;

    EXPECT_EQ(fr.target.id, 6u);
    EXPECT_EQ(fr.target.armors_num, 3u);
    EXPECT_FLOAT_EQ(fr.target.state[0], 1.0f);
    EXPECT_FLOAT_EQ(fr.target.state[11], 12.0f);
    EXPECT_EQ(fr.selection, FireResult::SelectionSource::Rear);

    // kTargetIdMap 常量表抽查
    EXPECT_EQ(kTargetIdMap.size(), 10u);
    EXPECT_EQ(kTargetIdMap[0].second, 0u);   // ""
    EXPECT_EQ(kTargetIdMap[1].second, 0u);   // "outpost"
    EXPECT_EQ(kTargetIdMap[6].second, 5u);   // "5"
    EXPECT_EQ(kTargetIdMap[7].second, 6u);   // "guard"
    EXPECT_EQ(kTargetIdMap[8].second, 7u);   // "base"
    EXPECT_EQ(kTargetIdMap[9].second, 7u);   // "base_big"（电控协议与 base 同码 7）
}

TEST(TypeSmoke, ControlSignalGimbalRefereeChassis)
{
    ControlSignal cs;
    cs.detect_color = MyColor::Red;
    cs.detect_color_changed = true;
    cs.reset_tracker = true;
    cs.rune_enable = true;
    EXPECT_EQ(cs.detect_color, MyColor::Red);
    EXPECT_TRUE(cs.detect_color_changed);

    GimbalState gs;
    gs.small_yaw_ready = true;
    gs.roll = 0.1;
    gs.pitch = 0.2;
    gs.small_yaw_abs = 0.3;
    gs.big_yaw_abs = 0.4;
    gs.small_yaw_rel = -0.5;
    EXPECT_TRUE(gs.small_yaw_ready);
    EXPECT_DOUBLE_EQ(gs.big_yaw_abs, 0.4);

    RefereeData rd;
    rd.red_1_robot_hp = 100;
    rd.blue_base_hp = 600;
    rd.game_progress = 4;
    rd.stage_remain_time = 200;
    rd.robot_id = 107;
    rd.current_hp = 550;
    rd.shooter_heat = 320;
    rd.team_color = true;
    rd.is_attacked = true;
    EXPECT_EQ(rd.red_1_robot_hp, 100u);
    EXPECT_EQ(rd.blue_base_hp, 600u);
    EXPECT_EQ(rd.robot_id, 107u);

    ChassisCommand cc;
    cc.linear_x = 1.0;
    cc.linear_y = 2.0;
    cc.angular_z = -1.5;
    cc.stop_gimbal_scan = true;
    cc.chassis_spin_vel = 3.25f;
    EXPECT_DOUBLE_EQ(cc.linear_x, 1.0);
    EXPECT_TRUE(cc.stop_gimbal_scan);
}
