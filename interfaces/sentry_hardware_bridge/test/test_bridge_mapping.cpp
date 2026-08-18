// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <chrono>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iterator>
#include <memory>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

#include "sentry_hardware_bridge/bridge_core.hpp"
#include "sentry_hardware_bridge/runtime_config.hpp"

namespace {

class RxTransport final : public sentry_hardware_bridge::FrameTransport {
public:
  std::deque<sentry_hardware_bridge::ReadResult> reads;
  bool open{true};

  std::optional<sentry_hardware_bridge::TransportError>
  write_frame(const std::vector<std::uint8_t> &,
              std::chrono::milliseconds) override {
    return std::nullopt;
  }
  sentry_hardware_bridge::ReadResult read_available() override {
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

std::vector<std::uint8_t> slice(const std::vector<std::uint8_t> &bytes,
                                const std::size_t offset,
                                const std::size_t length) {
  return {bytes.begin() + static_cast<std::ptrdiff_t>(offset),
          bytes.begin() + static_cast<std::ptrdiff_t>(offset + length)};
}

TEST(BridgeMapping, StoresOnlyDependencyCompleteRxPatches) {
  // Given: HP before team color, then RobotStatus, then the same HP frame.
  std::ifstream input(SENTRY_TEST_FIXTURE_PATH, std::ios::binary);
  const std::vector<std::uint8_t> fixture{std::istreambuf_iterator<char>(input),
                                          std::istreambuf_iterator<char>()};
  auto transport = std::make_unique<RxTransport>();
  transport->reads.push_back(slice(fixture, 52U, 35U));
  transport->reads.push_back(slice(fixture, 93U, 10U));
  transport->reads.push_back(slice(fixture, 52U, 35U));
  auto config = std::get<sentry_hardware_bridge::RuntimeConfig>(
      sentry_hardware_bridge::make_bench_config({"/dev/pts/1", 0.1, 0.4, 0.8}));
  sentry_hardware_bridge::BridgeCore core(std::move(config),
                                          std::move(transport));
  ASSERT_TRUE(core.start({}));

  // When: each complete RX frame is consumed in source order.
  core.tick(sentry_hardware_bridge::BridgeCore::TimePoint{} +
            std::chrono::milliseconds(1));
  const auto before_color = core.snapshot();
  core.tick(sentry_hardware_bridge::BridgeCore::TimePoint{} +
            std::chrono::milliseconds(2));
  const auto after_status = core.snapshot();
  core.tick(sentry_hardware_bridge::BridgeCore::TimePoint{} +
            std::chrono::milliseconds(3));
  const auto after_hp = core.snapshot();

  // Then: unavailable HP never becomes a payload, while complete patches do.
  EXPECT_FALSE(before_color.team_hp.has_value());
  EXPECT_EQ(before_color.bridge.hp_unavailable, 1U);
  ASSERT_TRUE(after_status.robot_status.has_value());
  EXPECT_EQ(after_status.robot_status->robot_id, 7U);
  ASSERT_TRUE(after_hp.team_hp.has_value());
  EXPECT_EQ(after_hp.team_hp->friend_hero, 109U);
  EXPECT_EQ(after_hp.parser.rx_frames, 3U);
}

} // namespace
