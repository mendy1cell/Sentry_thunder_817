// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <cmath>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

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
  const sentry_hardware_bridge::RobotControl control{true, {2.5F}};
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

  // Then: bytes match Task 6 exactly and every encoded frame decodes
  // successfully.
  EXPECT_EQ(vision_bytes, std::vector<std::uint8_t>(frozen.begin() + 103,
                                                    frozen.begin() + 155));
  EXPECT_EQ(twist_bytes, std::vector<std::uint8_t>(frozen.begin() + 155,
                                                   frozen.begin() + 182));
  EXPECT_EQ(rune_bytes, std::vector<std::uint8_t>(frozen.begin() + 182,
                                                  frozen.begin() + 206));
  EXPECT_EQ(control_bytes, std::vector<std::uint8_t>(frozen.begin() + 206,
                                                     frozen.begin() + 214));
  EXPECT_EQ(watchdog,
            std::vector<std::uint8_t>(frozen.begin() + 214, frozen.end()));
  for (const auto &bytes :
       {vision_bytes, twist_bytes, rune_bytes, control_bytes, watchdog}) {
    EXPECT_TRUE(std::holds_alternative<sentry_hardware_bridge::Packet>(
        sentry_hardware_bridge::decode(
            sentry_hardware_bridge::view_of(bytes),
            sentry_hardware_bridge::kSupportedSchemaVersion)));
  }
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
