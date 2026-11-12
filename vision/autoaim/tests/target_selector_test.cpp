// T7 目标选择测试：罐头序列驱动盲跟状态机全路径 + 三场景选择 + 0xA5 字段映射。
//
// 行为对齐源: rm_serial_driver.cpp:557-762
//   updateRearArmors    (IDLE→ACQUIRING→HANDOFF、盲跟、超时/完成复位)
//   publishSelectedTarget(前端新鲜度优先、allow_fire 锁存、选择来源)
//   sendDataVision      (0xA5 11 维字段序（dz2 内部保留）+ ID 映射表)
// 时间为测试注入的罐头时刻（double 秒），不依赖真实时钟。
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "fire_control/target_selector.hpp"
#include "packet_encoder.hpp"
#include "type/ArmorClass.hpp"
#include "type/FireResult.hpp"
#include "type/TrackResult.hpp"

namespace
{

using fire_control::RearArmorObservation;
using fire_control::RearHandoffState;
using fire_control::TargetSelector;

constexpr double kPi = 3.14159265358979323846;

GimbalState makeGimbal(double big_yaw_abs)
{
    GimbalState state;
    state.small_yaw_ready = true;
    state.roll = 0.0;
    state.pitch = 0.0;
    state.small_yaw_abs = big_yaw_abs;
    state.big_yaw_abs = big_yaw_abs;
    state.small_yaw_rel = 0.0;
    return state;
}

RearArmorObservation makeRearArmor(const std::string &number, double cam_x, double cam_y,
                                   double cam_z, double dist_to_center, const std::string &type = "small")
{
    RearArmorObservation armor;
    armor.number = number;
    armor.type = type;
    armor.cam_x = cam_x;
    armor.cam_y = cam_y;
    armor.cam_z = cam_z;
    armor.distance_to_image_center = dist_to_center;
    return armor;
}

// 前端 TrackResult：armor_state[i] = i+1，another_R=10, delta_y=11, another_dz=12
TrackResult makeFrontTrack(bool tracking, const std::string &id = "3", int armors_num = 4)
{
    TrackResult track;
    track.mode = AimMode::AutoAim;
    track.tracking = tracking;
    track.target_id = id;
    track.armors_num = armors_num;
    if (tracking)
    {
        Aim aim;
        aim.armor_state << 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0;
        aim.another_R = 10.0;
        aim.delta_y = 11.0;
        aim.another_dz = 12.0;
        track.aims.push_back(aim);
    }
    return track;
}

// 期望的 12 维内部状态（x,y,z,yaw,vx,vy,vz,v_yaw,r1,r2,dz,dz2，tracker_node.cpp:433-446
// 口径）；0xA5 全 12 维上线（52B，见 docs/PROTOCOL_404_ALIGNMENT.md）
const std::array<float, 12> &expectedFrontState()
{
    static const std::array<float, 12> state = {1.0f, 3.0f, 5.0f, 7.0f,  // x,y,z,yaw
                                                2.0f, 4.0f, 6.0f, 8.0f,  // vx,vy,vz,v_yaw
                                                9.0f, 10.0f, 11.0f, 12.0f}; // r1,r2,dz,dz2
    return state;
}

float readFloatLe(const std::vector<std::uint8_t> &bytes, std::size_t offset)
{
    float value = 0.0f;
    std::memcpy(&value, bytes.data() + offset, sizeof(float));
    return value;
}

} // namespace

// ---------------------------------------------------------------------------
// 场景一：前端新鲜 → 选前端；allow_fire 锁存 true
// ---------------------------------------------------------------------------
TEST(TargetSelector, FrontFreshSelectsFrontAndLatchesAllowFire)
{
    TargetSelector selector;

    const FireResult fire = selector.updateFrontTarget(makeFrontTrack(true), 100.0, AimMode::AutoAim);

    EXPECT_EQ(fire.selection, FireResult::SelectionSource::Front);
    EXPECT_TRUE(fire.target.tracking);
    EXPECT_TRUE(fire.target.allow_fire);
    EXPECT_TRUE(selector.rearAllowFireLatch());
    EXPECT_EQ(fire.target.id, 3u);
    EXPECT_EQ(fire.target.armors_num, 4u);
    EXPECT_EQ(fire.mode, AimMode::AutoAim);
    EXPECT_TRUE(fire.is_find_target);
    EXPECT_TRUE(fire.is_enable_fire);
    EXPECT_EQ(fire.target.state, expectedFrontState());
}

// ---------------------------------------------------------------------------
// 场景二：前端过期 + 后端有效 → 盲跟输出（Rear 选择，allow_fire=false）
// 场景三：双无效 → tracking=false 且 TargetState 全零
// ---------------------------------------------------------------------------
TEST(TargetSelector, FrontStaleRearValidThenBothInvalid)
{
    TargetSelector selector;
    selector.updateFrontTarget(makeFrontTrack(true), 100.0, AimMode::AutoAim);
    selector.updateGimbalState(makeGimbal(0.2));

    // 驱动后端锁定：3 帧确认（IDLE→ACQUIRING→HANDOFF）
    const RearArmorObservation armor = makeRearArmor("3", 0.0, 0.0, 1.0, 50.0);
    const FireResult acquiring1 = selector.updateRearArmors({armor}, 200.00, AimMode::AutoAim);
    const FireResult acquiring2 = selector.updateRearArmors({armor}, 200.05, AimMode::AutoAim);
    (void)acquiring1;
    (void)acquiring2;
    const FireResult locked = selector.updateRearArmors({armor}, 200.10, AimMode::AutoAim);
    ASSERT_EQ(selector.rearHandoffState(), RearHandoffState::HANDOFF);

    // handoff yaw = wrapAngle(0.2 + π + 0)，wrap 归一到 (-π, π] → 0.2 - π
    const double handoff_yaw = 0.2 - kPi;

    // 前端 age = 100.1s > 0.25s → 过期；后端 tracking 且 age=0 → 选后端
    EXPECT_EQ(locked.selection, FireResult::SelectionSource::Rear);
    EXPECT_TRUE(locked.target.tracking);
    EXPECT_FALSE(locked.target.allow_fire); // 后端选择不发火（:751 锁存）
    EXPECT_FALSE(selector.rearAllowFireLatch());
    EXPECT_EQ(locked.target.id, 3u);
    EXPECT_EQ(locked.target.armors_num, 4u); // guessArmorCount("3") = 4
    EXPECT_FLOAT_EQ(locked.target.state[3], static_cast<float>(handoff_yaw)); // yaw
    EXPECT_FLOAT_EQ(locked.target.state[8], 0.26f); // r1 = 默认半径
    EXPECT_FLOAT_EQ(locked.target.state[9], 0.26f); // r2
    EXPECT_FLOAT_EQ(locked.target.state[10], 0.0f); // dz = 0
    EXPECT_FLOAT_EQ(locked.target.state[11], 0.0f); // dz2 = 0
    EXPECT_FLOAT_EQ(locked.target.state[2], 0.0f);  // z = 0
    EXPECT_FLOAT_EQ(locked.target.state[4], 0.0f);  // vx = 0
    // x = range*cos(yaw)、y = range*sin(yaw)，range = |(0,0,1)| = 1
    EXPECT_FLOAT_EQ(locked.target.state[0], static_cast<float>(std::cos(handoff_yaw)));
    EXPECT_FLOAT_EQ(locked.target.state[1], static_cast<float>(std::sin(handoff_yaw)));

    // 前端恢复 → 选前端并把盲跟状态机复位（:747-748）
    const FireResult front_back = selector.updateFrontTarget(makeFrontTrack(true), 200.2, AimMode::AutoAim);
    EXPECT_EQ(front_back.selection, FireResult::SelectionSource::Front);
    EXPECT_TRUE(front_back.target.allow_fire);
    EXPECT_EQ(selector.rearHandoffState(), RearHandoffState::IDLE);

    // 双无效：前端不跟踪（age 也大）、后端 age = 200.5-200.1 = 0.4 > 0.25
    const FireResult none = selector.updateFrontTarget(makeFrontTrack(false), 200.5, AimMode::AutoAim);
    EXPECT_EQ(none.selection, FireResult::SelectionSource::None);
    EXPECT_FALSE(none.target.tracking);
    EXPECT_FALSE(none.target.allow_fire);
    EXPECT_EQ(none.target.id, 0u);
    EXPECT_EQ(none.target.armors_num, 0u);
    for (float value : none.target.state)
        EXPECT_FLOAT_EQ(value, 0.0f) << "TargetState must be all-zero when nothing is valid";
}

// ---------------------------------------------------------------------------
// 盲跟状态机全路径（对齐 rm_serial_driver.cpp:615-762）
// ---------------------------------------------------------------------------
TEST(TargetSelector, BlindFollowStateMachineFullPath)
{
    TargetSelector selector;

    // 0) GimbalState 门控（:566-574）：未收到 0x5E 时任何装甲帧都复位、不进入 ACQUIRING
    FireResult gated = selector.updateRearArmors({makeRearArmor("3", 0.0, 0.0, 1.0, 50.0)},
                                                 1.0, AimMode::AutoAim);
    EXPECT_EQ(selector.rearHandoffState(), RearHandoffState::IDLE);
    EXPECT_EQ(gated.selection, FireResult::SelectionSource::None);
    EXPECT_FALSE(gated.target.tracking);

    // 1) GimbalState 到达 → IDLE→ACQUIRING（:615-627），确认计数 1
    selector.updateGimbalState(makeGimbal(0.2));
    const RearArmorObservation armor = makeRearArmor("3", 0.0, 0.0, 1.0, 50.0);
    selector.updateRearArmors({armor}, 2.0, AimMode::AutoAim);
    EXPECT_EQ(selector.rearHandoffState(), RearHandoffState::ACQUIRING);

    // 2) 第二帧确认计数 2（<3 仍 ACQUIRING，后端目标 tracking=false）
    FireResult confirming = selector.updateRearArmors({armor}, 2.1, AimMode::AutoAim);
    EXPECT_EQ(selector.rearHandoffState(), RearHandoffState::ACQUIRING);
    EXPECT_FALSE(confirming.target.tracking);

    // 3) 第三帧确认计数 3 → HANDOFF 锁定，handoff yaw = wrapAngle(0.2 + π + 0)
    //    （wrap 归一到 (-π, π] → 0.2 - π）（:668-674）
    const double handoff_yaw = 0.2 - kPi;
    const FireResult locked = selector.updateRearArmors({armor}, 2.2, AimMode::AutoAim);
    EXPECT_EQ(selector.rearHandoffState(), RearHandoffState::HANDOFF);
    EXPECT_EQ(selector.rearLockedId(), "3");
    EXPECT_DOUBLE_EQ(selector.rearHandoffYaw(), handoff_yaw);
    EXPECT_TRUE(locked.target.tracking);
    EXPECT_EQ(locked.selection, FireResult::SelectionSource::Rear);

    const double locked_x = locked.target.state[0];
    const double locked_y = locked.target.state[1];

    // 4) 锁定装甲暂时丢失（场上只剩 "5"）且未完成未超时 → 盲跟（:686-704）：
    //    沿用上一帧目标（x/y 保持），仅覆写 tracking/id/yaw
    const FireResult blind_missing =
        selector.updateRearArmors({makeRearArmor("5", 0.0, 0.0, 1.0, 60.0)}, 2.3, AimMode::AutoAim);
    EXPECT_EQ(selector.rearHandoffState(), RearHandoffState::HANDOFF);
    EXPECT_TRUE(blind_missing.target.tracking);
    EXPECT_EQ(blind_missing.target.id, 3u);
    EXPECT_FLOAT_EQ(blind_missing.target.state[3], static_cast<float>(handoff_yaw));
    EXPECT_FLOAT_EQ(blind_missing.target.state[0], static_cast<float>(locked_x));
    EXPECT_FLOAT_EQ(blind_missing.target.state[1], static_cast<float>(locked_y));
    EXPECT_FALSE(blind_missing.target.allow_fire);

    // 5) 空装甲帧盲跟（:576-596）：同样保持 HANDOFF 与 tracking=true
    const FireResult blind_empty = selector.updateRearArmors({}, 2.4, AimMode::AutoAim);
    EXPECT_EQ(selector.rearHandoffState(), RearHandoffState::HANDOFF);
    EXPECT_TRUE(blind_empty.target.tracking);
    EXPECT_FLOAT_EQ(blind_empty.target.state[3], static_cast<float>(handoff_yaw));

    // 6) 盲跟超时（elapsed 2.5s ≥ 2.0s）→ 复位 IDLE，tracking=false（:598-603）
    const FireResult timed_out = selector.updateRearArmors({}, 2.2 + 2.5, AimMode::AutoAim);
    EXPECT_EQ(selector.rearHandoffState(), RearHandoffState::IDLE);
    EXPECT_FALSE(timed_out.target.tracking);
    EXPECT_EQ(timed_out.selection, FireResult::SelectionSource::None);
}

// handoff_done 路径：大 yaw 转到 handoff yaw 阈值内 → 复位（:578-579, :687-688）
TEST(TargetSelector, HandoffDonePathResetsWhenGimbalReachesYaw)
{
    TargetSelector selector;
    selector.updateGimbalState(makeGimbal(0.0));
    const RearArmorObservation armor = makeRearArmor("3", 0.0, 0.0, 1.0, 50.0);
    selector.updateRearArmors({armor}, 10.0, AimMode::AutoAim);
    selector.updateRearArmors({armor}, 10.1, AimMode::AutoAim);
    selector.updateRearArmors({armor}, 10.2, AimMode::AutoAim);
    ASSERT_EQ(selector.rearHandoffState(), RearHandoffState::HANDOFF);
    const double handoff_yaw = selector.rearHandoffYaw();

    // 云台大 yaw 到达 handoff yaw（< 5°阈值）→ handoff_done → 复位
    selector.updateGimbalState(makeGimbal(handoff_yaw + 0.5 * kPi / 180.0));
    const FireResult done = selector.updateRearArmors({}, 10.3, AimMode::AutoAim);
    EXPECT_EQ(selector.rearHandoffState(), RearHandoffState::IDLE);
    EXPECT_FALSE(done.target.tracking);
}

// 候选丢失回退（:633-644）：ACQUIRING 中候选号消失 → 候选重置为最近装甲、计数归 1
TEST(TargetSelector, AcquiringCandidateLostResetsToClosest)
{
    TargetSelector selector;
    selector.updateGimbalState(makeGimbal(0.0));
    selector.updateRearArmors({makeRearArmor("3", 0.0, 0.0, 1.0, 50.0)}, 20.0, AimMode::AutoAim);
    EXPECT_EQ(selector.rearHandoffState(), RearHandoffState::ACQUIRING);

    // "3" 消失，只剩 "5"（更近者 dist=10）与 "2"（dist=40）→ 候选切到 "5"
    selector.updateRearArmors({makeRearArmor("5", 0.0, 0.0, 1.0, 10.0),
                               makeRearArmor("2", 0.0, 0.0, 1.0, 40.0)},
                              20.1, AimMode::AutoAim);
    EXPECT_EQ(selector.rearHandoffState(), RearHandoffState::ACQUIRING);

    // 之后连续 3 帧 "5" 确认 → 锁定 "5"（若候选未重置，这里不会锁定）
    const RearArmorObservation armor5 = makeRearArmor("5", 0.0, 0.0, 1.0, 10.0);
    selector.updateRearArmors({armor5}, 20.2, AimMode::AutoAim);
    const FireResult locked = selector.updateRearArmors({armor5}, 20.3, AimMode::AutoAim);
    EXPECT_EQ(selector.rearHandoffState(), RearHandoffState::HANDOFF);
    EXPECT_EQ(selector.rearLockedId(), "5");
    EXPECT_EQ(locked.target.id, 5u);
}

// 确认计数的角度阈值语义（:647-653）：候选航向跳变超过 15° → 计数归 1
TEST(TargetSelector, ConfirmCounterResetsWhenCandidateYawJumps)
{
    TargetSelector selector;
    selector.updateGimbalState(makeGimbal(0.0));

    // 第 1 帧：rel_yaw = 0 → 计数 1
    selector.updateRearArmors({makeRearArmor("3", 0.0, 0.0, 1.0, 50.0)}, 30.0, AimMode::AutoAim);
    // 第 2 帧：rel_yaw = atan2(1,1) ≈ 45° > 15° → 计数归 1（而非 2）
    selector.updateRearArmors({makeRearArmor("3", -1.0, 0.0, 1.0, 50.0)}, 30.1, AimMode::AutoAim);
    EXPECT_EQ(selector.rearHandoffState(), RearHandoffState::ACQUIRING);
    // 第 3 帧：rel_yaw 回到 0（跳变 45°>15°）→ 计数再次归 1，仍不锁定
    selector.updateRearArmors({makeRearArmor("3", 0.0, 0.0, 1.0, 50.0)}, 30.2, AimMode::AutoAim);
    EXPECT_EQ(selector.rearHandoffState(), RearHandoffState::ACQUIRING);
    // 第 4、5 帧：连续两帧同航向 → 计数 2、3 → 锁定
    const RearArmorObservation armor = makeRearArmor("3", 0.0, 0.0, 1.0, 50.0);
    selector.updateRearArmors({armor}, 30.3, AimMode::AutoAim);
    const FireResult locked = selector.updateRearArmors({armor}, 30.4, AimMode::AutoAim);
    EXPECT_EQ(selector.rearHandoffState(), RearHandoffState::HANDOFF);
    EXPECT_TRUE(locked.target.tracking);
}

// ---------------------------------------------------------------------------
// FireResult ↔ 0xA5 字段映射（含 ID 字符串→uint8 表）
// ---------------------------------------------------------------------------
TEST(TargetSelector, FireResultToA5FieldMapping)
{
    TargetSelector selector;
    const FireResult fire =
        selector.updateFrontTarget(makeFrontTrack(true, "3", 4), 100.0, AimMode::AutoAim);

    const auto bytes = send_encoder::PacketEncoder::encode_vision(fire);
    ASSERT_EQ(bytes.size(), 52u);
    EXPECT_EQ(bytes[0], 0xA5);

    // 位域：tracking bit0 / allow_fire bit1 / id bits2-4 / armors_num bits5-7
    // = 1 | 2 | (3<<2) | (4<<5) = 0x8F
    EXPECT_EQ(bytes[1], 0x8F);

    // 12 float 字段序 = x,y,z,yaw,vx,vy,vz,v_yaw,r1,r2,dz,dz2（packet.hpp SendPacketVision）
    for (std::size_t i = 0; i < 12; ++i)
        EXPECT_FLOAT_EQ(readFloatLe(bytes, 2 + 4 * i), expectedFrontState()[i]) << "float #" << i;
}

TEST(TargetSelector, TargetIdMapLookupParity)
{
    // kTargetIdMap 全表往返（对齐 rm_serial_driver.cpp:510-512 ID_UNIT8_MAP）
    for (const auto &[name, code] : kTargetIdMap)
    {
        EXPECT_EQ(TargetSelector::encodeTargetId(std::string(name)), code) << "id='" << name << "'";
        EXPECT_EQ(send_encoder::PacketEncoder::encode_target_id(name), code) << "tx id='" << name << "'";
    }
    // 未知 id：对齐 ID_UNIT8_MAP.at() 抛出语义
    EXPECT_THROW(TargetSelector::encodeTargetId("42"), std::out_of_range);

    // base_big → 7 且不抛（电控协议与 base 同码 7；曾因缺表项每帧抛 out_of_range 丢目标）
    EXPECT_EQ(TargetSelector::encodeTargetId("base_big"), 7u);
    EXPECT_EQ(send_encoder::PacketEncoder::encode_target_id("base_big"), 7u);

    // guessArmorCount（:49-54）：outpost→3，其余→4（type 不参与）
    EXPECT_EQ(TargetSelector::guessArmorCount("outpost", "small"), 3u);
    EXPECT_EQ(TargetSelector::guessArmorCount("3", "small"), 4u);
    EXPECT_EQ(TargetSelector::guessArmorCount("base", "large"), 4u);
}

// 权威装甲类别表（type/ArmorClass.hpp）。PlannerControl 的本地镜像表删除后，
// 两表同步看护失去对象 —— 改为直接断言唯一权威表。
TEST(TargetSelector, ArmorClassAuthorityTable)
{
    EXPECT_EQ(kArmorClassNames.size(), 9u);
    EXPECT_EQ(kArmorClassCount, 9);
    EXPECT_STREQ(kArmorClassNames[0], "guard");
    EXPECT_STREQ(kArmorClassNames[8], "base_big");
}

// 后端 outpost 锁定时 armors_num=3 且 id=0（kTargetIdMap "outpost"→0）
TEST(TargetSelector, RearOutpostArmorCountAndId)
{
    TargetSelector selector;
    selector.updateGimbalState(makeGimbal(0.0));
    const RearArmorObservation outpost = makeRearArmor("outpost", 0.0, 0.0, 2.0, 50.0);
    selector.updateRearArmors({outpost}, 40.0, AimMode::AutoAim);
    selector.updateRearArmors({outpost}, 40.1, AimMode::AutoAim);
    const FireResult locked = selector.updateRearArmors({outpost}, 40.2, AimMode::AutoAim);
    EXPECT_EQ(selector.rearHandoffState(), RearHandoffState::HANDOFF);
    EXPECT_TRUE(locked.target.tracking);
    EXPECT_EQ(locked.target.id, 0u);
    EXPECT_EQ(locked.target.armors_num, 3u);
}

// 状态转移遥测事件（G20）：关键转移各产生一行
TEST(TargetSelector, EmitsTransitionEvents)
{
    TargetSelector selector;
    selector.updateRearArmors({makeRearArmor("3", 0.0, 0.0, 1.0, 50.0)}, 1.0, AimMode::AutoAim);
    selector.updateGimbalState(makeGimbal(0.0));
    selector.updateRearArmors({makeRearArmor("3", 0.0, 0.0, 1.0, 50.0)}, 2.0, AimMode::AutoAim);
    selector.updateRearArmors({makeRearArmor("3", 0.0, 0.0, 1.0, 50.0)}, 2.1, AimMode::AutoAim);
    selector.updateRearArmors({makeRearArmor("3", 0.0, 0.0, 1.0, 50.0)}, 2.2, AimMode::AutoAim);

    const auto events = selector.drainEvents();
    ASSERT_GE(events.size(), 2u);
    EXPECT_NE(events[0].find("gimbal_state acquired"), std::string::npos);
    bool has_acquiring = false, has_handoff = false;
    for (const auto &event : events)
    {
        if (event.find("IDLE->ACQUIRING") != std::string::npos)
            has_acquiring = true;
        if (event.find("ACQUIRING->HANDOFF") != std::string::npos)
            has_handoff = true;
    }
    EXPECT_TRUE(has_acquiring);
    EXPECT_TRUE(has_handoff);
    EXPECT_TRUE(selector.drainEvents().empty()); // drain 后清空
}
