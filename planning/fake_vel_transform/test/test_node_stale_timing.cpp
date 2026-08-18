// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <optional>
#include <string>
#include <unistd.h>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "stale_timing_harness.hpp"

namespace {
using namespace std::chrono_literals;
using fake_vel_transform::SteadyTime;
using fake_vel_transform::TransformStatus;
using fake_vel_transform::test::InputKind;
using fake_vel_transform::test::StaleTimingHarness;

struct StaleCase {
  const InputKind input;
  const TransformStatus status;
  const std::chrono::milliseconds timeout;
  const char *name;
};

class StaleTimingTest : public ::testing::TestWithParam<StaleCase> {
protected:
  static void SetUpTestSuite() {
    const auto domain = std::to_string(170 + (::getpid() % 30));
    ASSERT_EQ(::setenv("ROS_DOMAIN_ID", domain.c_str(), 1), 0);
    rclcpp::init(0, nullptr);
    rclcpp::get_logger("fake_vel_transform")
        .set_level(rclcpp::Logger::Level::Fatal);
  }

  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_P(StaleTimingTest, PublishesZeroByInputDeadlineAcrossOneHundredRuns) {
  const StaleCase test_case = GetParam();
  StaleTimingHarness harness;
  ASSERT_TRUE(harness.wait_until_matched());
  std::vector<std::chrono::microseconds> publisher_latencies;
  std::vector<std::chrono::microseconds> subscriber_latencies;
  std::vector<std::chrono::microseconds> delivery_latencies;
  publisher_latencies.reserve(100U);
  subscriber_latencies.reserve(100U);
  delivery_latencies.reserve(100U);

  for (std::size_t iteration = 0U; iteration < 100U; ++iteration) {
    std::optional<SteadyTime> baseline;
    if (test_case.input == InputKind::command) {
      ASSERT_TRUE(harness.send(InputKind::odometry).has_value());
      ASSERT_TRUE(harness.send(InputKind::plan).has_value());
      baseline = harness.send(InputKind::command);
    } else {
      const auto other_reference = test_case.input == InputKind::odometry
                                       ? InputKind::plan
                                       : InputKind::odometry;
      ASSERT_TRUE(harness.send(other_reference).has_value());
      ASSERT_TRUE(harness.send(InputKind::command).has_value());
      baseline = harness.send(test_case.input);
      ASSERT_TRUE(baseline.has_value());
      ASSERT_TRUE(harness.send(InputKind::command).has_value());
      harness.wait_until(*baseline + 50ms);
      ASSERT_TRUE(harness.send(other_reference).has_value());
      ASSERT_TRUE(harness.send(InputKind::command).has_value());
    }
    ASSERT_TRUE(baseline.has_value());
    const auto publication_start = harness.publication_count();
    const auto output_start = harness.output_count();

    const auto publication =
        harness.wait_for_publication(publication_start, test_case.status);
    ASSERT_TRUE(publication.has_value());
    EXPECT_TRUE(fake_vel_transform::test::exact_zero(publication->output));
    const auto subscriber =
        harness.wait_for_zero(output_start, publication->invoked_at);
    ASSERT_TRUE(subscriber.has_value());
    publisher_latencies.push_back(
        std::chrono::duration_cast<std::chrono::microseconds>(
            publication->invoked_at - *baseline));
    subscriber_latencies.push_back(
        std::chrono::duration_cast<std::chrono::microseconds>(
            subscriber->received_at - *baseline));
    delivery_latencies.push_back(
        std::chrono::duration_cast<std::chrono::microseconds>(
            subscriber->received_at - publication->invoked_at));
  }

  std::sort(publisher_latencies.begin(), publisher_latencies.end());
  std::sort(subscriber_latencies.begin(), subscriber_latencies.end());
  std::sort(delivery_latencies.begin(), delivery_latencies.end());
  RecordProperty("input", test_case.name);
  RecordProperty(
      "actual_timeout_us",
      std::chrono::duration_cast<std::chrono::microseconds>(test_case.timeout)
          .count());
  RecordProperty("publisher_boundary_min_us",
                 publisher_latencies.front().count());
  RecordProperty("publisher_boundary_max_us",
                 publisher_latencies.back().count());
  RecordProperty("publisher_boundary_p95_us", publisher_latencies[94U].count());
  RecordProperty("matched_subscriber_max_us",
                 subscriber_latencies.back().count());
  RecordProperty("matched_subscriber_p95_us",
                 subscriber_latencies[94U].count());
  RecordProperty("delivery_after_publication_max_us",
                 delivery_latencies.back().count());
  // Safety decision bound: the stale zero must be published neither early
  // (before the final watchdog period precedes the deadline) nor after it.
  EXPECT_GE(publisher_latencies.front(), test_case.timeout - 10ms - 100us);
  EXPECT_LE(publisher_latencies.back(), test_case.timeout);
  // Already-matched subscriber receipt must follow the safety publication
  // promptly; this bound covers DDS delivery plus single-executor callback
  // serialization and is deliberately not the safety guarantee itself.
  EXPECT_LE(delivery_latencies.back(), 10ms);
}

INSTANTIATE_TEST_SUITE_P(
    InputDeadline, StaleTimingTest,
    ::testing::Values(
        StaleCase{InputKind::command, TransformStatus::stale_command, 50ms,
                  "command"},
        StaleCase{InputKind::odometry, TransformStatus::stale_odometry, 80ms,
                  "odometry"},
        StaleCase{InputKind::plan, TransformStatus::stale_plan, 80ms, "plan"}));

} // namespace
