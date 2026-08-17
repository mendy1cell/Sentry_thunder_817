// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <string>
#include <unistd.h>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "external_transform_process.hpp"

namespace {
using namespace std::chrono_literals;
using fake_vel_transform::test::ExternalTransformProcess;
using fake_vel_transform::test::spin_until;

bool exact_zero(const geometry_msgs::msg::Twist &message) {
  const std::array<double, 6> values{message.linear.x,  message.linear.y,
                                     message.linear.z,  message.angular.x,
                                     message.angular.y, message.angular.z};
  return std::all_of(values.begin(), values.end(), [](const double value) {
    return value == 0.0 && !std::signbit(value);
  });
}

class DeliveryMetricsTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    const auto domain = std::to_string(200 + (::getpid() % 30));
    ASSERT_EQ(::setenv("ROS_DOMAIN_ID", domain.c_str(), 1), 0);
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(DeliveryMetricsTest,
       MeasuresTwentyLateDiscoverySamplesWithoutGuarantee) {
  // Given: one external publisher and an observer that repeatedly joins it.
  auto observer = std::make_shared<rclcpp::Node>("delivery_metrics_observer");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(observer);
  std::vector<std::chrono::microseconds> latencies;
  latencies.reserve(20U);
  ExternalTransformProcess transform;
  ASSERT_TRUE(transform.running());

  // When: twenty late subscribers complete DDS discovery and observe a zero.
  for (std::size_t iteration = 0U; iteration < 20U; ++iteration) {
    bool matched = false;
    std::vector<geometry_msgs::msg::Twist> outputs;
    rclcpp::SubscriptionOptions options;
    options.event_callbacks.matched_callback =
        [&matched](const rclcpp::MatchedInfo &match) {
          if (match.current_count_change > 0) {
            matched = true;
          }
        };
    auto subscription =
        observer->create_subscription<geometry_msgs::msg::Twist>(
            "/control/chassis_cmd_vel", rclcpp::QoS(10).reliable(),
            [&outputs](const geometry_msgs::msg::Twist &message) {
              outputs.push_back(message);
            },
            options);
    ASSERT_TRUE(spin_until(executor, [&]() { return matched; }, 500ms));
    outputs.clear();
    const auto matched_at = std::chrono::steady_clock::now();
    ASSERT_TRUE(
        spin_until(executor, [&]() { return !outputs.empty(); }, 500ms));
    latencies.push_back(std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - matched_at));
    EXPECT_TRUE(exact_zero(outputs.front()));
    subscription.reset();
    ASSERT_TRUE(spin_until(
        executor,
        [&]() {
          return observer->count_subscribers("/control/chassis_cmd_vel") == 0U;
        },
        500ms));
  }
  static_cast<void>(transform.stop());

  // Then: discovery telemetry is recorded without imposing a delivery bound.
  std::sort(latencies.begin(), latencies.end());
  const auto maximum = latencies.back();
  const auto p95 = latencies[18U];
  RecordProperty("late_discovery_guaranteed", "false");
  RecordProperty("late_discovery_max_us", maximum.count());
  RecordProperty("late_discovery_p95_us", p95.count());
}

TEST_F(DeliveryMetricsTest, BoundsUnsafeRateAndProcessCpu) {
  // Given: one matched observer and an unsafe external node.
  auto observer = std::make_shared<rclcpp::Node>("delivery_rate_observer");
  std::vector<geometry_msgs::msg::Twist> outputs;
  auto subscription = observer->create_subscription<geometry_msgs::msg::Twist>(
      "/control/chassis_cmd_vel", rclcpp::QoS(10).reliable(),
      [&outputs](const geometry_msgs::msg::Twist &message) {
        outputs.push_back(message);
      });
  ExternalTransformProcess transform;
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(observer);
  ASSERT_TRUE(spin_until(
      executor, [&]() { return subscription->get_publisher_count() == 1U; },
      500ms));
  ASSERT_TRUE(spin_until(executor, [&]() { return !outputs.empty(); }, 500ms));
  outputs.clear();

  // When: delivery and child CPU are observed for one second.
  const auto observed_at = std::chrono::steady_clock::now();
  static_cast<void>(spin_until(executor, []() { return false; }, 1000ms));
  const auto observed_for = std::chrono::steady_clock::now() - observed_at;
  const auto process = transform.stop();

  // Then: messages stay at or below 50 Hz and process CPU stays bounded.
  const double observed_seconds =
      std::chrono::duration<double>(observed_for).count();
  const double message_rate =
      static_cast<double>(outputs.size()) / observed_seconds;
  const double cpu_ratio =
      std::chrono::duration<double>(process.cpu_time).count() /
      std::chrono::duration<double>(process.wall_time).count();
  RecordProperty("message_rate_hz", message_rate);
  RecordProperty("process_cpu_percent", cpu_ratio * 100.0);
  EXPECT_LE(outputs.size(), 50U);
  EXPECT_LE(cpu_ratio, 0.5);
  EXPECT_TRUE(std::all_of(outputs.begin(), outputs.end(), exact_zero));
}

} // namespace
