// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <cmath>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "sentry_hardware_bridge/chassis_calibration.hpp"
#include "sentry_hardware_bridge/decoder.hpp"
#include "sentry_hardware_bridge/encoder.hpp"

namespace {

using sentry_hardware_bridge::EncodedFrame;
using sentry_hardware_bridge::ProtocolError;

std::vector<std::uint8_t> fixtures() {
  std::ifstream input(SENTRY_TEST_FIXTURE_PATH, std::ios::binary);
  return {std::istreambuf_iterator<char>(input),
          std::istreambuf_iterator<char>()};
}

std::vector<std::uint8_t> encoded(sentry_hardware_bridge::EncodeResult result) {
  EXPECT_TRUE(std::holds_alternative<EncodedFrame>(result));
  return std::get<EncodedFrame>(std::move(result)).bytes;
}

sentry_hardware_bridge::CommandLimits wide_limits() {
  const sentry_hardware_bridge::ComponentLimit limit{-10.0F, 10.0F};
  return {limit, limit, limit, limit, limit, limit};
}

TEST(Encode, MatchesAllFrozenTransmitFixturesAndRoundTrips) {
  // Given: representative typed commands with independent hardcoded values.
  const sentry_hardware_bridge::VisionTarget vision{
      true,   false,  6U,     4U,     {1.0F}, {2.0F},  {3.0F},  {4.0F},
      {5.0F}, {6.0F}, {7.0F}, {8.0F}, {9.0F}, {10.0F}, {11.0F}, {12.0F}};
  const sentry_hardware_bridge::ChassisTwist twist{{1.0F},  {-2.0F}, {3.0F},
                                                   {-4.0F}, {5.0F},  {-6.0F}};
  const sentry_hardware_bridge::RuneCommand rune{{1.25F}, {-2.5F}, {3.75F},
                                                 {-4.5F}, {5.5F},  true};
  const sentry_hardware_bridge::RobotControl control{
      sentry_hardware_bridge::kGimbalModeSectorScan,
      {2.5F},
      sentry_hardware_bridge::kChassisSpinModeConstant,
      {-1.25F},
      {0.75F}};
  const auto frozen = fixtures();

  // When: each command and the watchdog are encoded with the explicit schema
  // version.
  const auto vision_bytes = encoded(sentry_hardware_bridge::encode(
      vision, sentry_hardware_bridge::kSupportedSchemaVersion));
  const auto twist_bytes = encoded(sentry_hardware_bridge::encode(
      twist, wide_limits(), sentry_hardware_bridge::kSupportedSchemaVersion));
  const auto rune_bytes = encoded(sentry_hardware_bridge::encode(
      rune, sentry_hardware_bridge::kSupportedSchemaVersion));
  const auto control_bytes = encoded(sentry_hardware_bridge::encode(
      control, sentry_hardware_bridge::kSupportedSchemaVersion));
  const auto watchdog = encoded(sentry_hardware_bridge::encode_watchdog_zero(
      sentry_hardware_bridge::kSupportedSchemaVersion));

  // Then: bytes match v2 fixtures exactly and every encoded frame decodes
  // successfully.
  EXPECT_EQ(vision_bytes, std::vector<std::uint8_t>(frozen.begin() + 211,
                                                    frozen.begin() + 263));
  EXPECT_EQ(twist_bytes, std::vector<std::uint8_t>(frozen.begin() + 263,
                                                   frozen.begin() + 290));
  EXPECT_EQ(rune_bytes, std::vector<std::uint8_t>(frozen.begin() + 290,
                                                  frozen.begin() + 314));
  EXPECT_EQ(control_bytes, std::vector<std::uint8_t>(frozen.begin() + 314,
                                                     frozen.begin() + 330));
  EXPECT_EQ(watchdog,
            std::vector<std::uint8_t>(frozen.begin() + 330, frozen.end()));
  for (const auto &bytes :
       {vision_bytes, twist_bytes, rune_bytes, control_bytes, watchdog}) {
    EXPECT_TRUE(std::holds_alternative<sentry_hardware_bridge::Packet>(
        sentry_hardware_bridge::decode(
            sentry_hardware_bridge::view_of(bytes),
            sentry_hardware_bridge::kSupportedSchemaVersion)));
  }
}

TEST(Encode, RobotControlEncodesFlagsFloatsAndRejectsInvalidModesOrSpan) {
  const sentry_hardware_bridge::RobotControl constant_patrol{
      sentry_hardware_bridge::kGimbalModeAutoPatrol,
      {3.0F},
      sentry_hardware_bridge::kChassisSpinModeConstant,
      {0.0F},
      {0.0F}};
  const sentry_hardware_bridge::RobotControl lock_sine{
      sentry_hardware_bridge::kGimbalModeLockBearing,
      {3.0F},
      sentry_hardware_bridge::kChassisSpinModeSine,
      {1.5F},
      {0.25F}};
  const sentry_hardware_bridge::RobotControl bad_spin_mode{
      sentry_hardware_bridge::kGimbalModeAutoPatrol, {3.0F}, 2U, {0.0F}, {0.0F}};
  const sentry_hardware_bridge::RobotControl bad_gimbal_mode{
      3U, {3.0F}, sentry_hardware_bridge::kChassisSpinModeSine, {0.0F}, {0.0F}};
  const sentry_hardware_bridge::RobotControl bad_span_neg{
      sentry_hardware_bridge::kGimbalModeSectorScan,
      {0.0F},
      sentry_hardware_bridge::kChassisSpinModeSine,
      {0.0F},
      {-0.01F}};
  const sentry_hardware_bridge::RobotControl bad_span_over{
      sentry_hardware_bridge::kGimbalModeSectorScan,
      {0.0F},
      sentry_hardware_bridge::kChassisSpinModeSine,
      {0.0F},
      {3.2F}};

  const auto patrol_bytes = encoded(sentry_hardware_bridge::encode(
      constant_patrol, sentry_hardware_bridge::kSupportedSchemaVersion));
  const auto lock_bytes = encoded(sentry_hardware_bridge::encode(
      lock_sine, sentry_hardware_bridge::kSupportedSchemaVersion));
  const auto rej_spin = sentry_hardware_bridge::encode(
      bad_spin_mode, sentry_hardware_bridge::kSupportedSchemaVersion);
  const auto rej_gimbal = sentry_hardware_bridge::encode(
      bad_gimbal_mode, sentry_hardware_bridge::kSupportedSchemaVersion);
  const auto rej_neg = sentry_hardware_bridge::encode(
      bad_span_neg, sentry_hardware_bridge::kSupportedSchemaVersion);
  const auto rej_over = sentry_hardware_bridge::encode(
      bad_span_over, sentry_hardware_bridge::kSupportedSchemaVersion);

  EXPECT_EQ(patrol_bytes.size(), 16U);
  EXPECT_EQ(patrol_bytes[1], 0x04U);
  EXPECT_EQ(lock_bytes[1], 0x02U);
  ASSERT_TRUE(std::holds_alternative<ProtocolError>(rej_spin));
  EXPECT_EQ(std::get<ProtocolError>(rej_spin).field, "chassis_spin_mode");
  ASSERT_TRUE(std::holds_alternative<ProtocolError>(rej_gimbal));
  EXPECT_EQ(std::get<ProtocolError>(rej_gimbal).field, "gimbal_mode");
  ASSERT_TRUE(std::holds_alternative<ProtocolError>(rej_neg));
  EXPECT_EQ(std::get<ProtocolError>(rej_neg).field, "sector_half_span");
  ASSERT_TRUE(std::holds_alternative<ProtocolError>(rej_over));
  EXPECT_EQ(std::get<ProtocolError>(rej_over).field, "sector_half_span");

  const auto decoded = sentry_hardware_bridge::decode(
      sentry_hardware_bridge::view_of(lock_bytes),
      sentry_hardware_bridge::kSupportedSchemaVersion);
  ASSERT_TRUE(std::holds_alternative<sentry_hardware_bridge::Packet>(decoded));
  const auto control = std::get<sentry_hardware_bridge::RobotControl>(
      std::get<sentry_hardware_bridge::Packet>(decoded));
  EXPECT_EQ(control.gimbal_mode,
            sentry_hardware_bridge::kGimbalModeLockBearing);
  EXPECT_EQ(control.chassis_spin_mode,
            sentry_hardware_bridge::kChassisSpinModeSine);
  EXPECT_FLOAT_EQ(control.chassis_spin_velocity.value, 3.0F);
  EXPECT_FLOAT_EQ(control.gaze_yaw_world.value, 1.5F);
  EXPECT_FLOAT_EQ(control.sector_half_span.value, 0.25F);
}

// ---------------------------------------------------------------------------
// ChassisCalibration: gain + axis rotation compensating the firmware conventions.
// ROS command (x forward, y left)  ->  MCU (vx = left, vy = back):  (x, y) -> (y, -x).
// ---------------------------------------------------------------------------
sentry_hardware_bridge::ChassisTwist planar(const float x, const float y) {
  return {{x}, {y}, {0.0F}, {0.0F}, {0.0F}, {0.0F}};
}

TEST(ChassisCalibration, DefaultIsIdentityAndPassesTheCommandThrough) {
  const sentry_hardware_bridge::ChassisCalibration identity;
  EXPECT_TRUE(identity.is_identity());
  const auto out = sentry_hardware_bridge::calibrate(planar(0.3F, -0.2F), identity);
  EXPECT_FLOAT_EQ(out.linear_x.value, 0.3F);
  EXPECT_FLOAT_EQ(out.linear_y.value, -0.2F);
}

TEST(ChassisCalibration, ForwardBecomesMinusVyAndLeftBecomesPlusVx) {
  const sentry_hardware_bridge::ChassisCalibration c{5.0, -M_PI / 2.0};
  const auto forward = sentry_hardware_bridge::calibrate(planar(0.2F, 0.0F), c);
  EXPECT_NEAR(forward.linear_x.value, 0.0F, 1e-6F);   // MCU vx (left/right axis): none
  EXPECT_NEAR(forward.linear_y.value, -1.0F, 1e-6F);  // MCU -vy = forward, times the 5x gain
  const auto left = sentry_hardware_bridge::calibrate(planar(0.0F, 0.2F), c);
  EXPECT_NEAR(left.linear_x.value, 1.0F, 1e-6F);      // MCU +vx = left
  EXPECT_NEAR(left.linear_y.value, 0.0F, 1e-6F);
}

TEST(ChassisCalibration, MagnitudeIsScaledByTheGainOnlyAndZeroStaysPositiveZero) {
  const sentry_hardware_bridge::ChassisCalibration c{5.0, -M_PI / 2.0};
  const auto diagonal = sentry_hardware_bridge::calibrate(planar(0.3F, 0.4F), c);
  EXPECT_NEAR(std::hypot(diagonal.linear_x.value, diagonal.linear_y.value), 5.0F * 0.5F, 1e-5F);
  const auto zero = sentry_hardware_bridge::calibrate(planar(0.0F, 0.0F), c);
  EXPECT_EQ(zero.linear_x.value, 0.0F);
  EXPECT_EQ(zero.linear_y.value, 0.0F);
  EXPECT_FALSE(std::signbit(zero.linear_x.value));
  EXPECT_FALSE(std::signbit(zero.linear_y.value));
}

TEST(ChassisCalibration, NonFiniteInputStaysNonFiniteSoTheEncoderStillRejectsIt) {
  const sentry_hardware_bridge::ChassisCalibration c{5.0, -M_PI / 2.0};
  const auto out = sentry_hardware_bridge::calibrate(
      planar(std::numeric_limits<float>::quiet_NaN(), 0.1F), c);
  EXPECT_FALSE(std::isfinite(out.linear_x.value) && std::isfinite(out.linear_y.value));
}

TEST(ChassisCalibration, RejectsAbsurdSettings) {
  using sentry_hardware_bridge::ChassisCalibration;
  using sentry_hardware_bridge::valid;
  EXPECT_TRUE(valid(ChassisCalibration{5.0, -M_PI / 2.0}));
  EXPECT_FALSE(valid(ChassisCalibration{0.0, 0.0}));
  EXPECT_FALSE(valid(ChassisCalibration{50.0, 0.0}));
  EXPECT_FALSE(valid(ChassisCalibration{-1.0, 0.0}));
  EXPECT_FALSE(valid(ChassisCalibration{1.0, 10.0}));
  EXPECT_FALSE(valid(ChassisCalibration{std::numeric_limits<double>::quiet_NaN(), 0.0}));
}

TEST(ChassisCalibration, ProfileSpeedCapStillBindsTheUncompensatedCommand) {
  // Profile cap 0.5 m/s; the encoder limit is scaled by the gain, so the compensated frame is accepted
  // at 0.5 m/s of intent (2.5 on the wire) and rejected as soon as the intent exceeds the cap.
  const sentry_hardware_bridge::ChassisCalibration c{5.0, -M_PI / 2.0};
  const sentry_hardware_bridge::ComponentLimit cap{-0.5F, 0.5F};
  const sentry_hardware_bridge::ComponentLimit wide = sentry_hardware_bridge::scaled(cap, c.linear_gain);
  const sentry_hardware_bridge::CommandLimits limits{wide, wide, wide, {-1.0F, 1.0F}, {-1.0F, 1.0F}, {-1.0F, 1.0F}};
  const auto at_cap = sentry_hardware_bridge::encode(
      sentry_hardware_bridge::calibrate(planar(0.5F, 0.0F), c), limits,
      sentry_hardware_bridge::kSupportedSchemaVersion);
  EXPECT_TRUE(std::holds_alternative<EncodedFrame>(at_cap));
  const auto over = sentry_hardware_bridge::encode(
      sentry_hardware_bridge::calibrate(planar(0.55F, 0.0F), c), limits,
      sentry_hardware_bridge::kSupportedSchemaVersion);
  EXPECT_TRUE(std::holds_alternative<ProtocolError>(over));
}

TEST(Encode, AcceptsLimitsAtBoundaryAndRejectsJustOver) {
  // Given: a chassis command exactly at all inclusive profile limits.
  const sentry_hardware_bridge::ChassisTwist boundary{
      {1.0F}, {-1.0F}, {1.0F}, {-1.0F}, {1.0F}, {-1.0F}};
  const sentry_hardware_bridge::ComponentLimit limit{-1.0F, 1.0F};
  const sentry_hardware_bridge::CommandLimits limits{limit, limit, limit,
                                                     limit, limit, limit};
  const sentry_hardware_bridge::ChassisTwist over{
      {std::nextafter(1.0F, 2.0F)}, {-1.0F}, {1.0F}, {-1.0F}, {1.0F}, {-1.0F}};

  // When: the boundary and just-over commands are encoded.
  const auto accepted = sentry_hardware_bridge::encode(
      boundary, limits, sentry_hardware_bridge::kSupportedSchemaVersion);
  const auto rejected = sentry_hardware_bridge::encode(
      over, limits, sentry_hardware_bridge::kSupportedSchemaVersion);

  // Then: the boundary succeeds and the just-over component yields a typed
  // error only.
  EXPECT_TRUE(std::holds_alternative<EncodedFrame>(accepted));
  ASSERT_TRUE(std::holds_alternative<ProtocolError>(rejected));
  EXPECT_EQ(std::get<ProtocolError>(rejected).code,
            sentry_hardware_bridge::ProtocolErrorCode::out_of_range);
  EXPECT_EQ(std::get<ProtocolError>(rejected).field, "linear_x");
}

TEST(Encode, RejectsNonfiniteAndInvalidVisionFieldsWithoutBytes) {
  // Given: nonfinite chassis input and an overflowing packed vision id.
  const sentry_hardware_bridge::ChassisTwist nonfinite{
      {std::numeric_limits<float>::infinity()},
      {0.0F},
      {0.0F},
      {0.0F},
      {0.0F},
      {0.0F}};
  const sentry_hardware_bridge::VisionTarget invalid_id{
      false,  false,  8U,     0U,     {0.0F}, {0.0F}, {0.0F}, {0.0F},
      {0.0F}, {0.0F}, {0.0F}, {0.0F}, {0.0F}, {0.0F}, {0.0F}, {0.0F}};

  // When: both invalid commands cross the encoder boundary.
  const auto bad_float = sentry_hardware_bridge::encode(
      nonfinite, wide_limits(),
      sentry_hardware_bridge::kSupportedSchemaVersion);
  const auto bad_bits = sentry_hardware_bridge::encode(
      invalid_id, sentry_hardware_bridge::kSupportedSchemaVersion);

  // Then: each result is only a typed error and contains no encoded payload
  // alternative.
  EXPECT_TRUE(std::holds_alternative<ProtocolError>(bad_float));
  EXPECT_TRUE(std::holds_alternative<ProtocolError>(bad_bits));
}

} // namespace
