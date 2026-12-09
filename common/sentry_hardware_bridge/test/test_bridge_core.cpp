// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

#include "sentry_hardware_bridge/bridge_core.hpp"
#include "sentry_hardware_bridge/encoder.hpp"
#include "sentry_hardware_bridge/runtime_config.hpp"

namespace {
using sentry_hardware_bridge::BridgeCore;
using sentry_hardware_bridge::BridgeState;
using sentry_hardware_bridge::ChassisTwist;
using sentry_hardware_bridge::EncodedFrame;
using sentry_hardware_bridge::FrameTransport;
using sentry_hardware_bridge::MetersPerSecond;
using sentry_hardware_bridge::RadiansPerSecond;
using sentry_hardware_bridge::ReadResult;
using sentry_hardware_bridge::RuntimeConfig;
using sentry_hardware_bridge::StopReason;
using sentry_hardware_bridge::TransportError;
using sentry_hardware_bridge::TransportErrorCode;

class RecordingTransport final : public FrameTransport {
public:
  std::vector<std::vector<std::uint8_t>> writes;
  std::deque<ReadResult> reads;
  std::optional<std::size_t> fail_write_number;
  bool open{true};

  std::optional<TransportError>
  write_frame(const std::vector<std::uint8_t> &frame,
              std::chrono::milliseconds) override {
    writes.push_back(frame);
    if (fail_write_number && writes.size() == *fail_write_number) {
      return TransportError{TransportErrorCode::poll_timeout, 0};
    }
    return std::nullopt;
  }
  ReadResult read_available() override {
    if (reads.empty()) {
      return std::vector<std::uint8_t>{};
    }
    const auto result = std::visit(
        [](const auto &value) -> sentry_hardware_bridge::ReadResult {
          return value;
        },
        reads.front());
    reads.pop_front();
    return result;
  }
  void close() noexcept override { open = false; }
  bool is_open() const noexcept override { return open; }
};

RuntimeConfig bench_config() {
  const auto result =
      sentry_hardware_bridge::make_bench_config({"/dev/pts/1", 0.1, 0.4, 0.8});
  return std::get<RuntimeConfig>(result);
}

ChassisTwist command(const float linear_x) {
  return {{linear_x}, {0.1F}, {0.0F}, {0.0F}, {0.0F}, {0.2F}};
}

std::vector<std::uint8_t> watchdog_frame() {
  return std::get<EncodedFrame>(
             sentry_hardware_bridge::encode_watchdog_zero(
                 sentry_hardware_bridge::kSupportedSchemaVersion))
      .bytes;
}

std::vector<std::uint8_t> fixture() {
  std::ifstream input(SENTRY_TEST_FIXTURE_PATH, std::ios::binary);
  return {std::istreambuf_iterator<char>(input),
          std::istreambuf_iterator<char>()};
}

TEST(BridgeCore, WatchdogSendsOneZeroKeepsLinkOpenAndResumesOnNextCommand) {
  // Given: a bridge with a deterministic writable transport.
  auto transport = std::make_unique<RecordingTransport>();
  auto *recording = transport.get();
  BridgeCore core(bench_config(), std::move(transport));
  const BridgeCore::TimePoint start{};

  // When: startup, a valid command, and the exact stale deadline occur, with a
  // second tick that must not repeat the zero.
  ASSERT_TRUE(core.start(start));
  ASSERT_TRUE(core.handle_command(command(0.25F), start));
  core.tick(start + std::chrono::milliseconds(99));
  const auto before_deadline = recording->writes.size();
  core.tick(start + std::chrono::milliseconds(100));
  core.tick(start + std::chrono::milliseconds(150));

  // Then: exactly one watchdog zero is written and the link stays open.
  ASSERT_EQ(before_deadline, 2U);
  ASSERT_EQ(recording->writes.size(), 3U);
  EXPECT_EQ(recording->writes.front(), watchdog_frame());
  EXPECT_NE(recording->writes[1], watchdog_frame());
  EXPECT_EQ(recording->writes.back(), watchdog_frame());
  EXPECT_EQ(core.snapshot().state, BridgeState::active);
  EXPECT_EQ(core.snapshot().stop_reason, StopReason::none);
  EXPECT_TRUE(core.snapshot().watchdog_expired);
  EXPECT_EQ(core.snapshot().bridge.watchdog_trips, 1U);
  EXPECT_TRUE(recording->open);

  // When: the command source comes back and later goes silent again.
  EXPECT_TRUE(
      core.handle_command(command(0.2F), start + std::chrono::milliseconds(151)));
  EXPECT_FALSE(core.snapshot().watchdog_expired);
  core.tick(start + std::chrono::milliseconds(251));

  // Then: the command is forwarded and the watchdog re-arms for a second trip.
  ASSERT_EQ(recording->writes.size(), 5U);
  EXPECT_NE(recording->writes[3], watchdog_frame());
  EXPECT_EQ(recording->writes.back(), watchdog_frame());
  EXPECT_EQ(core.snapshot().bridge.watchdog_trips, 2U);
  EXPECT_EQ(core.snapshot().state, BridgeState::active);
}

TEST(BridgeCore, WatchdogZeroWriteFailureStopsPermanently) {
  // Given: a transport whose watchdog zero write (the third write) fails.
  auto transport = std::make_unique<RecordingTransport>();
  transport->fail_write_number = 3U;
  auto *recording = transport.get();
  BridgeCore core(bench_config(), std::move(transport));
  const BridgeCore::TimePoint start{};
  ASSERT_TRUE(core.start(start));
  ASSERT_TRUE(core.handle_command(command(0.25F), start));

  // When: the watchdog expires.
  core.tick(start + std::chrono::milliseconds(100));
  core.handle_command(command(0.1F), start + std::chrono::milliseconds(101));

  // Then: a failed safety write is a transport fault that latches the stop.
  EXPECT_EQ(core.snapshot().state, BridgeState::stopped);
  EXPECT_EQ(core.snapshot().stop_reason, StopReason::command_write);
  EXPECT_FALSE(recording->open);
  EXPECT_EQ(recording->writes.size(), 3U);
}

TEST(BridgeCore, InvalidOrFailedCommandAttemptsOneZeroAndStopsPermanently) {
  // Given: one bridge receiving NaN and one transport failing its command
  // write.
  auto invalid_transport = std::make_unique<RecordingTransport>();
  auto *invalid_recording = invalid_transport.get();
  BridgeCore invalid(bench_config(), std::move(invalid_transport));
  ASSERT_TRUE(invalid.start({}));
  auto failing_transport = std::make_unique<RecordingTransport>();
  failing_transport->fail_write_number = 2U;
  auto *failing_recording = failing_transport.get();
  BridgeCore failing(bench_config(), std::move(failing_transport));
  ASSERT_TRUE(failing.start({}));

  // When: the invalid value and deterministic write timeout occur.
  invalid.handle_command(command(std::nanf("")), {});
  failing.handle_command(command(0.25F), {});
  invalid.handle_command(command(0.1F), {});
  failing.handle_command(command(0.1F), {});

  // Then: each fault has one safety-zero attempt and no subsequent output.
  ASSERT_EQ(invalid_recording->writes.size(), 2U);
  EXPECT_EQ(invalid_recording->writes.back(), watchdog_frame());
  ASSERT_EQ(failing_recording->writes.size(), 3U);
  EXPECT_EQ(failing_recording->writes.back(), watchdog_frame());
  EXPECT_EQ(invalid.snapshot().state, BridgeState::stopped);
  EXPECT_EQ(failing.snapshot().state, BridgeState::stopped);
}

TEST(BridgeCore, RejectsInfiniteAndOutOfLimitCommandsWithoutNonzeroBytes) {
  // Given: nonfinite and over-limit chassis components at the ROS boundary.
  const std::array<float, 2> invalid_values{
      std::numeric_limits<float>::infinity(), 0.400001F};
  for (const auto invalid_value : invalid_values) {
    auto transport = std::make_unique<RecordingTransport>();
    auto *recording = transport.get();
    BridgeCore core(bench_config(), std::move(transport));
    ASSERT_TRUE(core.start({}));

    // When: one invalid command reaches the core.
    core.handle_command(command(invalid_value), {});

    // Then: only startup and fault zeros are attempted before permanent stop.
    ASSERT_EQ(recording->writes.size(), 2U);
    EXPECT_EQ(recording->writes.front(), watchdog_frame());
    EXPECT_EQ(recording->writes.back(), watchdog_frame());
    EXPECT_EQ(core.snapshot().state, BridgeState::stopped);
  }
}

TEST(StreamParser, ResynchronizesFragmentsBadCrcUnknownTruncationAndTxEcho) {
  // Given: valid RX/TX fixtures mixed with corruption and fragmentation.
  const auto bytes = fixture();
  std::vector<std::uint8_t> rx(bytes.begin(), bytes.begin() + 28);
  auto bad = rx;
  bad.back() ^= 0x01U;
  const auto tx = watchdog_frame();
  sentry_hardware_bridge::StreamParser parser(
      std::string(sentry_hardware_bridge::kSupportedSchemaVersion));

  // When: the stream is delivered iteratively in adversarial pieces.
  EXPECT_TRUE(parser.push({0x01U, rx[0], rx[1]}).empty());
  std::vector<std::uint8_t> remainder(rx.begin() + 2, rx.end());
  remainder.insert(remainder.end(), bad.begin(), bad.end());
  remainder.insert(remainder.end(), tx.begin(), tx.end());
  const auto packets = parser.push(remainder);
  parser.push({rx[0], rx[1]});
  parser.finish_truncated();

  // Then: only the valid RX packet becomes payload and counters remain bounded.
  ASSERT_EQ(packets.size(), 1U);
  EXPECT_TRUE(std::holds_alternative<sentry_hardware_bridge::VisionState>(
      packets.front()));
  EXPECT_EQ(parser.counters().rx_frames, 1U);
  EXPECT_EQ(parser.counters().malformed_frames, 1U);
  EXPECT_EQ(parser.counters().tx_echoes, 1U);
  EXPECT_GE(parser.counters().unknown_bytes, 1U);
  EXPECT_EQ(parser.counters().truncated_frames, 1U);
  EXPECT_LE(parser.buffered_bytes(),
            4U * sentry_hardware_bridge::kMaximumFrameLength);
}

TEST(BridgeCore, ReadDisconnectAttemptsZeroClosesAndNeverReadsAgain) {
  // Given: a started bridge whose next read reports disconnect.
  auto transport = std::make_unique<RecordingTransport>();
  transport->reads.push_back(
      TransportError{TransportErrorCode::disconnected, 0});
  auto *recording = transport.get();
  BridgeCore core(bench_config(), std::move(transport));
  ASSERT_TRUE(core.start({}));

  // When: the bridge polls the failed transport twice.
  core.tick(BridgeCore::TimePoint{} + std::chrono::milliseconds(1));
  core.tick(BridgeCore::TimePoint{} + std::chrono::milliseconds(2));

  // Then: one fault zero is attempted, the fd closes, and state is permanent.
  ASSERT_EQ(recording->writes.size(), 2U);
  EXPECT_EQ(recording->writes.back(), watchdog_frame());
  EXPECT_FALSE(recording->open);
  EXPECT_EQ(core.snapshot().stop_reason, StopReason::read_fault);
}

TEST(BridgeCore, TwistSpinUsesTwoFramesAndStopsBothOnTimeout) {
  auto transport = std::make_unique<RecordingTransport>();
  auto *wire = transport.get();
  BridgeCore core(bench_config(), std::move(transport), true);
  const BridgeCore::TimePoint now{};
  ASSERT_TRUE(core.start(now));
  ASSERT_EQ(wire->writes.size(), 2U);
  EXPECT_EQ(wire->writes[0][0], 0xA3);
  EXPECT_EQ(wire->writes[1][0], 0xA4);
  ASSERT_TRUE(core.handle_robot_control(
      {sentry_hardware_bridge::kGimbalModeSectorScan,
       {0.0F},
       sentry_hardware_bridge::kChassisSpinModeSine,
       {-1.25F},
       {0.75F}},
      now));
  ASSERT_TRUE(core.handle_command(command(0.3F), now));
  ASSERT_EQ(wire->writes.size(), 4U);
  EXPECT_EQ(wire->writes[2][0], 0xA4);
  EXPECT_EQ(wire->writes[3][0], 0xA3);
  EXPECT_EQ(wire->writes[3][1], 0x05U);  // sector_scan (1) + constant spin (4)
  auto expected = std::get<EncodedFrame>(sentry_hardware_bridge::encode(
      sentry_hardware_bridge::RobotControl{
          sentry_hardware_bridge::kGimbalModeSectorScan,
          {0.2F},
          sentry_hardware_bridge::kChassisSpinModeConstant,
          {-1.25F},
          {0.75F}},
      sentry_hardware_bridge::kSupportedSchemaVersion)).bytes;
  EXPECT_EQ(wire->writes[3], expected);
  core.tick(now + std::chrono::milliseconds(101));
  ASSERT_EQ(wire->writes.size(), 6U);
  expected = std::get<EncodedFrame>(sentry_hardware_bridge::encode(
      sentry_hardware_bridge::RobotControl{
          sentry_hardware_bridge::kGimbalModeSectorScan,
          {0.0F},
          sentry_hardware_bridge::kChassisSpinModeConstant,
          {-1.25F},
          {0.75F}},
      sentry_hardware_bridge::kSupportedSchemaVersion)).bytes;
  EXPECT_EQ(wire->writes[4], expected);
  EXPECT_EQ(wire->writes[5], watchdog_frame());
  EXPECT_TRUE(core.snapshot().watchdog_expired);
}

TEST(BridgeCore, FailedSpinFrameAttemptsBothStopFramesAndLatchesFault) {
  auto transport = std::make_unique<RecordingTransport>();
  auto *wire = transport.get();
  BridgeCore core(bench_config(), std::move(transport), true);
  const BridgeCore::TimePoint now{};
  ASSERT_TRUE(core.start(now));
  wire->fail_write_number = 4U;
  EXPECT_FALSE(core.handle_command(command(0.3F), now));
  ASSERT_EQ(wire->writes.size(), 6U);
  EXPECT_EQ(wire->writes[4][0], 0xA3);
  EXPECT_EQ(wire->writes[5], watchdog_frame());
  EXPECT_EQ(core.snapshot().state, BridgeState::stopped);
}

TEST(BridgeCore, ConflictingExternalSpinAndInvalidGimbalModeCannotOverwriteTwist) {
  auto transport = std::make_unique<RecordingTransport>();
  auto *wire = transport.get();
  BridgeCore core(bench_config(), std::move(transport), true);
  const BridgeCore::TimePoint now{};
  ASSERT_TRUE(core.start(now));
  EXPECT_FALSE(core.handle_robot_control(
      {sentry_hardware_bridge::kGimbalModeAutoPatrol,
       {0.5F},
       sentry_hardware_bridge::kChassisSpinModeConstant,
       {0.0F},
       {0.0F}},
      now));
  EXPECT_EQ(core.snapshot().state, BridgeState::stopped);
  ASSERT_EQ(wire->writes.size(), 4U);
  EXPECT_EQ(wire->writes[2][0], 0xA3);
  EXPECT_EQ(wire->writes[3][0], 0xA4);

  auto transport2 = std::make_unique<RecordingTransport>();
  BridgeCore core2(bench_config(), std::move(transport2), true);
  ASSERT_TRUE(core2.start(now));
  EXPECT_FALSE(core2.handle_robot_control(
      {3U, {0.0F}, sentry_hardware_bridge::kChassisSpinModeSine, {0.0F}, {0.0F}},
      now));
  EXPECT_EQ(core2.snapshot().state, BridgeState::stopped);
  EXPECT_EQ(core2.snapshot().stop_reason, StopReason::rejected_command);
}

} // namespace
