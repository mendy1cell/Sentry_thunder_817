// T11 — rune chain tests:
//   1) CurveFitter: synthetic sine+drift angle series (big-rune motion model)
//      -> auto type determination picks BIG, prediction residual < threshold.
//   2) TrajectoryCompensator: 10 m / 28 m/s -> pitch analytic cross-check
//      (ideal closed form + resistance self-consistency).
//   3) 0xA6 SendPacketRune loopback: encode -> CRC verify -> fromVector decode.
// gen1 retirement (task 9): the gen1 dual-model load test and the gen1
// packRuneInfos seam tests were removed together with nn_detector /
// nn_rune_detector — the gen2 rune packing seam lives in
// tests/thunder_detector_test.cpp (ThunderRunePack).
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "packet_encoder.hpp"
#include "protocol/crc.hpp"
#include "protocol/packet.hpp"
#include "rune/trajectory_compensator.hpp"
#include "tracker_manager/curve_fitter.hpp"
#include "tracker_manager/rune_types.hpp"
#include "type/FireResult.hpp"

namespace
{

FireResult make_rune_sample()
{
    FireResult fire;
    fire.mode = AimMode::SmallRune;
    fire.rune_cmd.yaw = 12.5;
    fire.rune_cmd.pitch = 3.25;
    fire.rune_cmd.yaw_diff = -1.75;
    fire.rune_cmd.pitch_diff = 0.5;
    fire.rune_cmd.distance = 6.25;
    fire.rune_cmd.fire_advice = true;
    return fire;
}

}  // namespace

// ---------------------------------------------------------------------------
// CurveFitter — synthetic sine fit (big-rune motion model)
// ---------------------------------------------------------------------------

TEST(RuneCurveFitter, FitsSyntheticSineBigRune)
{
    using namespace tracker_manager;

    CurveFitter fitter(MotionType::UNKNOWN);
    fitter.setAutoTypeDetermined(true);

    // Ground truth big-rune motion: -(a/omega)*cos(omega*t) + b*t (anti-clockwise).
    const double a = 1.0, omega = 1.9, b = 0.8;
    const auto gt = [&](double t) { return -(a / omega) * std::cos(omega * t) + b * t; };

    const int kPoints = 100;
    const double kSpan = 3.0;
    for (int i = 0; i < kPoints; ++i)
    {
        const double t = kSpan * i / (kPoints - 1);
        fitter.update(t, gt(t));
    }

    ASSERT_TRUE(fitter.statusVerified());
    EXPECT_EQ(fitter.getType(), MotionType::BIG);

    for (int i = 0; i <= 10; ++i)
    {
        const double t = kSpan * i / 10.0;
        EXPECT_NEAR(fitter.predict(t), gt(t), 0.08) << "predict@" << t;
    }
}

// ---------------------------------------------------------------------------
// TrajectoryCompensator — 10 m / 28 m/s pitch analytic cross-check
// ---------------------------------------------------------------------------

TEST(RuneCompensator, IdealPitchMatchesClosedForm)
{
    rune::IdealCompensator compensator;
    compensator.velocity = 28.0;
    compensator.gravity = 9.8;
    compensator.iteration_times = 30;

    const Eigen::Vector3d target(10.0, 0.0, 0.0);
    double pitch = 0.0;
    ASSERT_TRUE(compensator.compensate(target, pitch));

    // Analytic ideal pitch: tan(theta) = g*d / (2 v^2 cos^2(theta)), fixed-point.
    const double d = 10.0, v = 28.0, g = 9.8;
    double theta = 0.0;
    for (int i = 0; i < 20; ++i)
        theta = std::atan(g * d / (2.0 * v * v * std::cos(theta) * std::cos(theta)));

    EXPECT_NEAR(pitch, theta, 1e-3);
    EXPECT_NEAR(theta, 0.0624, 2e-3);  // ~3.58 deg sanity
}

TEST(RuneCompensator, ResistancePitchAboveIdealWithinBounds)
{
    rune::ResistanceCompensator compensator;
    compensator.velocity = 28.0;
    compensator.gravity = 9.8;
    compensator.resistance = 0.01;
    compensator.iteration_times = 30;

    const Eigen::Vector3d target(10.0, 0.0, 0.0);
    double pitch = 0.0;
    ASSERT_TRUE(compensator.compensate(target, pitch));

    EXPECT_GT(pitch, 0.0624);   // drag lengthens flight -> more drop -> steeper pitch
    EXPECT_LT(pitch, 0.09);
}

// ---------------------------------------------------------------------------
// 0xA6 SendPacketRune loopback
// ---------------------------------------------------------------------------

TEST(RuneEncode, LengthHeaderAndCrc)
{
    const auto bytes = send_encoder::PacketEncoder::encode_rune(make_rune_sample());
    EXPECT_EQ(bytes.size(), 24u);
    EXPECT_EQ(bytes.size(), sizeof(frame_protocol::SendPacketRune));
    EXPECT_EQ(bytes[0], 0xA6);
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(bytes.data(), static_cast<std::uint32_t>(bytes.size())));
}

TEST(RuneEncode, LoopbackAllFields)
{
    const FireResult sample = make_rune_sample();
    const auto bytes = send_encoder::PacketEncoder::encode_rune(sample);
    const auto q = frame_protocol::fromVector<frame_protocol::SendPacketRune>(bytes);

    EXPECT_FLOAT_EQ(q.yaw, static_cast<float>(sample.rune_cmd.yaw));
    EXPECT_FLOAT_EQ(q.pitch, static_cast<float>(sample.rune_cmd.pitch));
    EXPECT_FLOAT_EQ(q.yaw_diff, static_cast<float>(sample.rune_cmd.yaw_diff));
    EXPECT_FLOAT_EQ(q.pitch_diff, static_cast<float>(sample.rune_cmd.pitch_diff));
    EXPECT_FLOAT_EQ(q.distance, static_cast<float>(sample.rune_cmd.distance));
    EXPECT_EQ(q.fire_advice, sample.rune_cmd.fire_advice);
}
TEST(RuneEncode, ZeroRuneCmdEncodesZeroPayload)
{
    const auto bytes = send_encoder::PacketEncoder::encode_rune(FireResult{});
    const auto q = frame_protocol::fromVector<frame_protocol::SendPacketRune>(bytes);

    EXPECT_FLOAT_EQ(q.yaw, 0.0f);
    EXPECT_FLOAT_EQ(q.pitch, 0.0f);
    EXPECT_FLOAT_EQ(q.distance, 0.0f);
    EXPECT_EQ(q.fire_advice, false);
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(bytes.data(), static_cast<std::uint32_t>(bytes.size())));
}
