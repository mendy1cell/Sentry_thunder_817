// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>
#include <limits>
#include <optional>
#include <random>
#include <string_view>
#include <vector>

#include <gtest/gtest.h>

#include "sentry_hardware_bridge/crc.hpp"
#include "sentry_hardware_bridge/decoder.hpp"
#include "sentry_hardware_bridge/encoder.hpp"

namespace {

using sentry_hardware_bridge::EncodedFrame;
using sentry_hardware_bridge::Packet;
using sentry_hardware_bridge::ProtocolError;

std::vector<std::uint8_t> fixtures() {
  std::ifstream input(SENTRY_TEST_FIXTURE_PATH, std::ios::binary);
  return {std::istreambuf_iterator<char>(input),
          std::istreambuf_iterator<char>()};
}

void finish_crc(std::vector<std::uint8_t> &frame) {
  const auto crc =
      sentry_hardware_bridge::crc16({frame.data(), frame.size() - 2U});
  frame[frame.size() - 2U] = static_cast<std::uint8_t>(crc & 0xFFU);
  frame[frame.size() - 1U] = static_cast<std::uint8_t>((crc >> 8U) & 0xFFU);
}

void write_bits(std::vector<std::uint8_t> &frame, const std::size_t offset,
                const std::uint32_t bits) {
  frame[offset] = static_cast<std::uint8_t>(bits & 0xFFU);
  frame[offset + 1U] = static_cast<std::uint8_t>((bits >> 8U) & 0xFFU);
  frame[offset + 2U] = static_cast<std::uint8_t>((bits >> 16U) & 0xFFU);
  frame[offset + 3U] = static_cast<std::uint8_t>((bits >> 24U) & 0xFFU);
}

ProtocolError rejected(const std::vector<std::uint8_t> &frame,
                       const std::string_view version =
                           sentry_hardware_bridge::kSupportedSchemaVersion) {
  const auto result = sentry_hardware_bridge::decode(
      sentry_hardware_bridge::view_of(frame), version);
  EXPECT_TRUE(std::holds_alternative<ProtocolError>(result));
  return std::get<ProtocolError>(result);
}

sentry_hardware_bridge::CommandLimits unlimited() {
  const sentry_hardware_bridge::ComponentLimit limit{
      std::numeric_limits<float>::lowest(), std::numeric_limits<float>::max()};
  return {limit, limit, limit, limit, limit, limit};
}

struct ReencodeVisitor {
  std::optional<std::vector<std::uint8_t>>
  operator()(const sentry_hardware_bridge::VisionState &) const {
    return std::nullopt;
  }
  std::optional<std::vector<std::uint8_t>>
  operator()(const sentry_hardware_bridge::GimbalState &) const {
    return std::nullopt;
  }
  std::optional<std::vector<std::uint8_t>>
  operator()(const sentry_hardware_bridge::AllRobotHp &) const {
    return std::nullopt;
  }
  std::optional<std::vector<std::uint8_t>>
  operator()(const sentry_hardware_bridge::GameStatus &) const {
    return std::nullopt;
  }
  std::optional<std::vector<std::uint8_t>>
  operator()(const sentry_hardware_bridge::RobotStatus &) const {
    return std::nullopt;
  }
  std::optional<std::vector<std::uint8_t>>
  operator()(const sentry_hardware_bridge::VisionTarget &value) const {
    return bytes(sentry_hardware_bridge::encode(
        value, sentry_hardware_bridge::kSupportedSchemaVersion));
  }
  std::optional<std::vector<std::uint8_t>>
  operator()(const sentry_hardware_bridge::ChassisTwist &value) const {
    return bytes(sentry_hardware_bridge::encode(
        value, unlimited(), sentry_hardware_bridge::kSupportedSchemaVersion));
  }
  std::optional<std::vector<std::uint8_t>>
  operator()(const sentry_hardware_bridge::RuneCommand &value) const {
    return bytes(sentry_hardware_bridge::encode(
        value, sentry_hardware_bridge::kSupportedSchemaVersion));
  }
  std::optional<std::vector<std::uint8_t>>
  operator()(const sentry_hardware_bridge::RobotControl &value) const {
    return bytes(sentry_hardware_bridge::encode(
        value, sentry_hardware_bridge::kSupportedSchemaVersion));
  }

  static std::optional<std::vector<std::uint8_t>>
  bytes(sentry_hardware_bridge::EncodeResult result) {
    if (!std::holds_alternative<EncodedFrame>(result)) {
      return std::nullopt;
    }
    return std::get<EncodedFrame>(std::move(result)).bytes;
  }
};

TEST(Malformed, RejectsVersionHeaderLengthAndCrcBeforePayload) {
  // Given: one valid frame and independent malformed boundary variants.
  const auto container = fixtures();
  const std::vector<std::uint8_t> valid(container.begin(),
                                        container.begin() + 28);
  auto bad_crc = valid;
  bad_crc[2] ^= 1U;
  auto extra = valid;
  extra.push_back(0U);

  // When: unsupported versions, empty/header-only, unknown, short, extra, and
  // corrupt frames decode.
  const auto bad_version = rejected(valid, "");
  const auto empty = rejected({});
  const auto header_only = rejected({0x5AU});
  const auto unknown = rejected({0x01U});
  const auto short_frame =
      rejected(std::vector<std::uint8_t>(valid.begin(), valid.end() - 1));
  const auto long_frame = rejected(extra);
  const auto corrupt = rejected(bad_crc);

  // Then: each produces only its typed error category and no packet
  // alternative.
  EXPECT_EQ(bad_version.code,
            sentry_hardware_bridge::ProtocolErrorCode::unsupported_version);
  EXPECT_EQ(empty.code, sentry_hardware_bridge::ProtocolErrorCode::empty_frame);
  EXPECT_EQ(header_only.code,
            sentry_hardware_bridge::ProtocolErrorCode::length_mismatch);
  EXPECT_EQ(unknown.code,
            sentry_hardware_bridge::ProtocolErrorCode::unknown_header);
  EXPECT_EQ(short_frame.code,
            sentry_hardware_bridge::ProtocolErrorCode::length_mismatch);
  EXPECT_EQ(long_frame.code,
            sentry_hardware_bridge::ProtocolErrorCode::length_mismatch);
  EXPECT_EQ(corrupt.code, sentry_hardware_bridge::ProtocolErrorCode::bad_crc);
}

TEST(Malformed, RejectsReservedBoolNanAndInfinityAfterValidCrc) {
  // Given: valid frames mutated in one field and repaired with independent CRC
  // bytes.
  const auto container = fixtures();
  std::vector<std::uint8_t> reserved(container.begin(), container.begin() + 28);
  reserved[1] |= 0x08U;
  finish_crc(reserved);
  std::vector<std::uint8_t> boolean(container.begin() + 93,
                                    container.begin() + 103);
  boolean[6] = 2U;
  finish_crc(boolean);
  auto nan = reserved;
  nan[1] = 0x07U;
  write_bits(nan, 2U, 0x7FC00000U);
  finish_crc(nan);
  auto infinity = nan;
  write_bits(infinity, 2U, 0x7F800000U);
  finish_crc(infinity);

  // When: the structurally complete frames cross the decoder boundary.
  const auto bad_reserved = rejected(reserved);
  const auto bad_bool = rejected(boolean);
  const auto bad_nan = rejected(nan);
  const auto bad_infinity = rejected(infinity);

  // Then: field-specific typed validation errors are returned without payloads.
  EXPECT_EQ(bad_reserved.code,
            sentry_hardware_bridge::ProtocolErrorCode::reserved_bits_set);
  EXPECT_EQ(bad_bool.code,
            sentry_hardware_bridge::ProtocolErrorCode::invalid_bool);
  EXPECT_EQ(bad_bool.field, "team_color");
  EXPECT_EQ(bad_nan.code,
            sentry_hardware_bridge::ProtocolErrorCode::nonfinite_value);
  EXPECT_EQ(bad_infinity.code,
            sentry_hardware_bridge::ProtocolErrorCode::nonfinite_value);
}

TEST(Malformed, RejectsReservedFlagBitsInRobotControlAfterValidCrc) {
  // Given: the golden robot_control frame with reserved flag bit 2 set and a
  // repaired CRC.
  const auto container = fixtures();
  std::vector<std::uint8_t> control(container.begin() + 206,
                                    container.begin() + 214);
  control[1] |= 0x04U;
  finish_crc(control);

  // When: the structurally complete frame crosses the decoder boundary.
  const auto bad_flags = rejected(control);

  // Then: it is a typed reserved-bits error, not a silently accepted frame.
  EXPECT_EQ(bad_flags.code,
            sentry_hardware_bridge::ProtocolErrorCode::reserved_bits_set);
  EXPECT_EQ(bad_flags.field, "flags");
}

TEST(Fuzz, DeterministicFramesNeverThrowAndAcceptedTxReencodeExactly) {
  // Given: deterministic random bytes, all lengths through max plus sixteen,
  // and mixed versions.
  std::mt19937 generator(0x27A809U);
  std::uniform_int_distribution<unsigned int> byte_distribution(0U, 255U);
  std::uniform_int_distribution<std::size_t> length_distribution(
      0U, sentry_hardware_bridge::kMaximumFrameLength + 16U);
  std::uniform_int_distribution<unsigned int> version_distribution(0U, 3U);
  std::size_t calls = 0U;
  std::size_t accepted = 0U;

  // When: every required length and fifty thousand random frame/version pairs
  // are decoded.
  for (std::size_t length = 0U;
       length <= sentry_hardware_bridge::kMaximumFrameLength + 16U; ++length) {
    std::vector<std::uint8_t> frame(length, 0U);
    const auto result = sentry_hardware_bridge::decode(
        sentry_hardware_bridge::view_of(frame),
        sentry_hardware_bridge::kSupportedSchemaVersion);
    EXPECT_TRUE(std::holds_alternative<ProtocolError>(result));
    ++calls;
  }
  for (std::size_t iteration = 0U; iteration < 50000U; ++iteration) {
    std::vector<std::uint8_t> frame(length_distribution(generator));
    for (auto &byte : frame) {
      byte = static_cast<std::uint8_t>(byte_distribution(generator));
    }
    const std::string_view version =
        version_distribution(generator) == 0U
            ? sentry_hardware_bridge::kSupportedSchemaVersion
            : "unsupported";
    const auto result = sentry_hardware_bridge::decode(
        sentry_hardware_bridge::view_of(frame), version);
    if (std::holds_alternative<Packet>(result)) {
      ++accepted;
      const auto reencoded =
          std::visit(ReencodeVisitor{}, std::get<Packet>(result));
      if (reencoded.has_value()) {
        EXPECT_EQ(*reencoded, frame);
      }
    } else {
      EXPECT_TRUE(std::holds_alternative<ProtocolError>(result));
    }
    ++calls;
  }

  // Then: all 50,069 calls complete with only typed results and no implicit
  // publication surface.
  EXPECT_EQ(calls, 50069U);
  EXPECT_LE(accepted, calls);
}

} // namespace
