// T5 mapping/state-machine test consolidation (plan integrate-power-rune T5).
//
// Three groups, 14 gtest cases:
//   (i)   class map  — mapRuneClassForPowerRune (5 cases)
//   (ii)  is_big latch — PowerRuneBigLatch (3 cases)
//   (iii) rune_cmd golden — fire_control::make_power_rune_cmd (6 cases)
//
// GOLDEN VALUES ARE HAND-COMPUTED FROM THE AUTHORITY TABLE
// (plan "串联拓扑与全局约定 → rune_cmd 映射表"), NOT by calling the
// implementation. Authority formulas:
//   yaw        = wrapAngle(send.yaw) * 180/π            (同号初始映射)
//   pitch      = send.pitch * 180/π
//   yaw_diff   = cmd.yaw − ecs.yaw*180/π
//   pitch_diff = cmd.pitch − (−ecs.pitch)*180/π         (current_pitch 取负)
//   distance   = −1.0                                   (哨兵)
//   fire_advice= is_enable_fire && is_find_buff && (has_ecs ? ecs.is_ready : false)
//   guard      = is_find_buff==0 || !isfinite(yaw) || !isfinite(pitch)
//                → 全零 + fire_advice=false + distance=−1
//
// FLOAT ANCHOR (matters for the 1e-9 tolerance): RuneSendData.yaw/pitch are
// FLOAT (vendored interface), so the sample radian literals quantize to
//   (double)0.52f  = 0.5199999809265136719
//   (double)-0.13f = -0.1299999952316284180
// ECSData.yaw/pitch are double (0.40 / -0.10 pass through bit-identically).
// Hand-computed with 180/π = 57.29577951308232...:
//   yaw        = 0.5199999809265136719 * 180/π  =  29.7938042539725
//   pitch      = -0.1299999952316284180 * 180/π =  -7.4484510634931
//   yaw_diff   = (0.5199999809265136719 − 0.40) * 180/π = 6.8754924487396
//   pitch_diff = (-0.1299999952316284180 + −0.10) * 180/π = -13.1780290148014
//   distance   = -1.0
//   fire_advice = true (sample A: is_enable_fire=1, is_find_buff=1, is_ready=true)

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <optional>

#include "fire_control/power_rune_cmd.hpp"
#include "power_rune_interface.hpp"
#include "tracker_manager/power_rune_adapt.hpp"
#include "type/ECSData.hpp"
#include "type/FireResult.hpp"

namespace
{

constexpr double kTol = 1e-9;

// Sample constants (task-mandated values; send side float, ecs side double).
constexpr float kSampleYawRad = 0.52f;     // -> 0.5199999809265136719 as double
constexpr float kSamplePitchRad = -0.13f;  // -> -0.1299999952316284180 as double
constexpr double kEcsYawRad = 0.40;
constexpr double kEcsPitchRad = -0.10;

// Hand-derived golden angles from the authority table (see file header).
constexpr double kExpYaw = 29.7938042539725;    // wrapAngle(0.52f)*180/π
constexpr double kExpPitch = -7.4484510634931;  // -0.13f*180/π
constexpr double kExpYawDiff = 6.8754924487396;      // (0.52f − 0.40)*180/π
constexpr double kExpPitchDiff = -13.1780290148014;  // (−0.13f + −0.10)*180/π

power_rune::RuneSendData makeSampleSend()
{
    // RuneSendData field order: yaw, pitch, is_find_buff, mode, is_enable_fire.
    power_rune::RuneSendData send{};
    send.yaw = kSampleYawRad;
    send.pitch = kSamplePitchRad;
    send.is_find_buff = 1;
    send.mode = 1;  // aim — unused by the mapper
    send.is_enable_fire = 1;
    return send;
}

ECSData makeSampleEcs(bool is_ready)
{
    ECSData ecs{};
    ecs.enemy_color = MyColor::Blue;
    ecs.mode = AimMode::SmallRune;
    ecs.is_ready = is_ready;
    ecs.yaw = kEcsYawRad;
    ecs.pitch = kEcsPitchRad;
    return ecs;
}

}  // namespace

// (i) class map -------------------------------------------------------------
TEST(RuneClassMap, ZeroMapsToZero)
{
    EXPECT_EQ(tracker_manager::mapRuneClassForPowerRune(0, false), 0);
}

TEST(RuneClassMap, OneMapsToOne)
{
    EXPECT_EQ(tracker_manager::mapRuneClassForPowerRune(1, false), 1);
}

TEST(RuneClassMap, TwoMapsToOne)
{
    // id==2 (big-rune hit) maps to "already hit" == 1.
    EXPECT_EQ(tracker_manager::mapRuneClassForPowerRune(2, true), 1);
}

TEST(RuneClassMap, BigDropsSmallHitId1)
{
    // is_big=true drops id==1 detections (small-rune hit, invalid in big mode).
    EXPECT_EQ(tracker_manager::mapRuneClassForPowerRune(1, true), std::nullopt);
}

TEST(RuneClassMap, SmallDropsBigHitId2)
{
    // !is_big drops id==2 detections (big-rune hit, invalid in small mode).
    EXPECT_EQ(tracker_manager::mapRuneClassForPowerRune(2, false), std::nullopt);
}

// (ii) is_big latch ---------------------------------------------------------
TEST(RuneBigLatch, SetOnClass2)
{
    tracker_manager::PowerRuneBigLatch latch;
    EXPECT_FALSE(latch.value());
    latch.onFrame(true);
    EXPECT_TRUE(latch.value());
}

TEST(RuneBigLatch, HoldsWithoutClass2)
{
    // Latch, NOT a window count: once set it stays set across class-2-free frames.
    tracker_manager::PowerRuneBigLatch latch;
    latch.onFrame(true);
    for (int i = 0; i < 5; ++i)
        latch.onFrame(false);
    EXPECT_TRUE(latch.value());
}

TEST(RuneBigLatch, ResetClears)
{
    tracker_manager::PowerRuneBigLatch latch;
    latch.onFrame(true);
    latch.reset();
    EXPECT_FALSE(latch.value());
}

// (iii) rune_cmd golden -----------------------------------------------------
TEST(RuneCmdGolden, SampleAFullMapping)
{
    const power_rune::RuneSendData send = makeSampleSend();
    const ECSData ecs = makeSampleEcs(true);
    const FireResult::RuneCmd cmd = fire_control::make_power_rune_cmd(send, ecs, true);

    EXPECT_NEAR(cmd.yaw, kExpYaw, kTol);          // 29.7938042539725
    EXPECT_NEAR(cmd.pitch, kExpPitch, kTol);      // -7.4484510634931
    EXPECT_NEAR(cmd.yaw_diff, kExpYawDiff, kTol);     // 6.8754924487396
    EXPECT_NEAR(cmd.pitch_diff, kExpPitchDiff, kTol); // -13.1780290148014
    EXPECT_DOUBLE_EQ(cmd.distance, -1.0);
    EXPECT_TRUE(cmd.fire_advice);
}

TEST(RuneCmdGolden, NotReadyStillComputesAngles)
{
    const power_rune::RuneSendData send = makeSampleSend();
    const ECSData ecs = makeSampleEcs(false);  // is_ready = false
    const FireResult::RuneCmd cmd = fire_control::make_power_rune_cmd(send, ecs, true);

    // Angles still computed; only fire_advice is gated by is_ready.
    EXPECT_NEAR(cmd.yaw, kExpYaw, kTol);
    EXPECT_NEAR(cmd.pitch, kExpPitch, kTol);
    EXPECT_NEAR(cmd.yaw_diff, kExpYawDiff, kTol);
    EXPECT_NEAR(cmd.pitch_diff, kExpPitchDiff, kTol);
    EXPECT_DOUBLE_EQ(cmd.distance, -1.0);
    EXPECT_FALSE(cmd.fire_advice);
}

TEST(RuneCmdGolden, NoBuffSentinelAllZero)
{
    power_rune::RuneSendData send = makeSampleSend();
    send.is_find_buff = 0;
    const ECSData ecs = makeSampleEcs(true);
    const FireResult::RuneCmd cmd = fire_control::make_power_rune_cmd(send, ecs, true);

    EXPECT_DOUBLE_EQ(cmd.yaw, 0.0);
    EXPECT_DOUBLE_EQ(cmd.pitch, 0.0);
    EXPECT_DOUBLE_EQ(cmd.yaw_diff, 0.0);
    EXPECT_DOUBLE_EQ(cmd.pitch_diff, 0.0);
    EXPECT_DOUBLE_EQ(cmd.distance, -1.0);
    EXPECT_FALSE(cmd.fire_advice);
}

TEST(RuneCmdGolden, YawNaNAllZero)
{
    power_rune::RuneSendData send = makeSampleSend();
    send.yaw = std::numeric_limits<float>::quiet_NaN();
    const ECSData ecs = makeSampleEcs(true);
    const FireResult::RuneCmd cmd = fire_control::make_power_rune_cmd(send, ecs, true);

    EXPECT_DOUBLE_EQ(cmd.yaw, 0.0);
    EXPECT_DOUBLE_EQ(cmd.pitch, 0.0);
    EXPECT_DOUBLE_EQ(cmd.yaw_diff, 0.0);
    EXPECT_DOUBLE_EQ(cmd.pitch_diff, 0.0);
    EXPECT_DOUBLE_EQ(cmd.distance, -1.0);
    EXPECT_FALSE(cmd.fire_advice);
}

TEST(RuneCmdGolden, PitchInfAllZero)
{
    power_rune::RuneSendData send = makeSampleSend();
    send.pitch = std::numeric_limits<float>::infinity();
    const ECSData ecs = makeSampleEcs(true);
    const FireResult::RuneCmd cmd = fire_control::make_power_rune_cmd(send, ecs, true);

    EXPECT_DOUBLE_EQ(cmd.yaw, 0.0);
    EXPECT_DOUBLE_EQ(cmd.pitch, 0.0);
    EXPECT_DOUBLE_EQ(cmd.yaw_diff, 0.0);
    EXPECT_DOUBLE_EQ(cmd.pitch_diff, 0.0);
    EXPECT_DOUBLE_EQ(cmd.distance, -1.0);
    EXPECT_FALSE(cmd.fire_advice);
}

TEST(RuneCmdGolden, NoEcsFireAdviceFalse)
{
    const power_rune::RuneSendData send = makeSampleSend();
    const ECSData ecs{};  // all-zero cache (PlannerControl.last_ecs_ default)
    const FireResult::RuneCmd cmd = fire_control::make_power_rune_cmd(send, ecs, false);

    // Angles still computed; yaw_diff/pitch_diff degrade to cmd.yaw/cmd.pitch
    // (ecs.yaw == ecs.pitch == 0).
    EXPECT_NEAR(cmd.yaw, kExpYaw, kTol);
    EXPECT_NEAR(cmd.pitch, kExpPitch, kTol);
    EXPECT_NEAR(cmd.yaw_diff, kExpYaw, kTol);
    EXPECT_NEAR(cmd.pitch_diff, kExpPitch, kTol);
    EXPECT_DOUBLE_EQ(cmd.distance, -1.0);
    EXPECT_FALSE(cmd.fire_advice);  // has_ecs == false
}
