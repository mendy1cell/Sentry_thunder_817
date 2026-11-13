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
#include <example_interfaces/msg/float32.hpp>
#include <example_interfaces/msg/bool.hpp>
#include <gtest/gtest.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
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

geometry_msgs::msg::Quaternion yaw(const double angle) {
  geometry_msgs::msg::Quaternion result;
  result.z = std::sin(angle / 2.0);
  result.w = std::cos(angle / 2.0);
  return result;
}

class PeriodicZeroTest : public ::testing::TestWithParam<bool> {
protected:
  static void SetUpTestSuite() {
    const auto domain = std::to_string(100 + (::getpid() % 100));
    ASSERT_EQ(::setenv("ROS_DOMAIN_ID", domain.c_str(), 1), 0);
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_P(PeriodicZeroTest, SubscriberObservesRepeatedUnsafeZeroAfterDiscovery) {
  // Given: a volatile external subscriber created before or after the node.
  auto observer = std::make_shared<rclcpp::Node>("periodic_zero_observer");
  std::vector<geometry_msgs::msg::Twist> outputs;
  bool matched = false;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription;
  const auto subscribe = [&]() {
    rclcpp::SubscriptionOptions options;
    options.event_callbacks.matched_callback =
        [&matched](const rclcpp::MatchedInfo &match) {
          if (match.current_count_change > 0) {
            matched = true;
          }
        };
    subscription = observer->create_subscription<geometry_msgs::msg::Twist>(
        "/control/chassis_cmd_vel", rclcpp::QoS(10).reliable(),
        [&outputs](const geometry_msgs::msg::Twist &message) {
          outputs.push_back(message);
        },
        options);
  };
  if (GetParam()) {
    subscribe();
  }
  ExternalTransformProcess transform;
  ASSERT_TRUE(transform.running());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(observer);
  ASSERT_TRUE(spin_until(
      executor,
      [&]() {
        return observer->count_publishers("/control/chassis_cmd_vel") == 1U;
      },
      500ms));
  if (!GetParam()) {
    subscribe();
  }
  ASSERT_TRUE(spin_until(executor, [&]() { return matched; }, 500ms));
  outputs.clear();

  // When: the subscriber completes eventual DDS discovery.
  const bool first_period =
      spin_until(executor, [&]() { return !outputs.empty(); }, 500ms);
  const bool repeated =
      spin_until(executor, [&]() { return outputs.size() >= 3U; }, 70ms);

  // Then: repeated positive zeros are observable after discovery.
  EXPECT_TRUE(first_period);
  EXPECT_TRUE(repeated);
  EXPECT_TRUE(std::all_of(outputs.begin(), outputs.end(), exact_zero));
}

INSTANTIATE_TEST_SUITE_P(SubscriberOrdering, PeriodicZeroTest,
                         ::testing::Values(true, false));

TEST_F(PeriodicZeroTest, PublishesNonzeroOnlyOnCommandAfterAllReferencesFresh) {
  // Given: an external transform with discovered command and reference inputs.
  auto source = std::make_shared<rclcpp::Node>("periodic_zero_source");
  std::vector<geometry_msgs::msg::Twist> outputs;
  auto output = source->create_subscription<geometry_msgs::msg::Twist>(
      "/control/chassis_cmd_vel", rclcpp::QoS(10).reliable(),
      [&outputs](const geometry_msgs::msg::Twist &message) {
        outputs.push_back(message);
      });
  auto command = source->create_publisher<geometry_msgs::msg::Twist>(
      "/control/nav_cmd_vel", rclcpp::QoS(10).reliable());
  auto odometry = source->create_publisher<nav_msgs::msg::Odometry>(
      "/localization/odometry", rclcpp::QoS(10).reliable());
  auto plan = source->create_publisher<nav_msgs::msg::Path>(
      "/local_plan", rclcpp::QoS(10).reliable());
  ExternalTransformProcess transform;
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(source);
  ASSERT_TRUE(spin_until(
      executor, [&]() { return command->get_subscription_count() == 1U; },
      500ms));
  ASSERT_TRUE(
      spin_until(executor, [&]() { return outputs.size() >= 2U; }, 500ms));
  outputs.clear();
  geometry_msgs::msg::Twist command_message;
  command_message.linear.x = 0.5;
  nav_msgs::msg::Odometry odometry_message;
  odometry_message.header.frame_id = "map";
  odometry_message.child_frame_id = "base_link";
  odometry_message.pose.pose.orientation = yaw(0.0);
  nav_msgs::msg::Path plan_message;
  plan_message.header.frame_id = "map";
  plan_message.poses.resize(1U);
  plan_message.poses.front().pose.orientation = yaw(0.0);

  // When: command precedes references, then a new command follows readiness.
  command->publish(command_message);
  ASSERT_TRUE(spin_until(executor, [&]() { return !outputs.empty(); }, 30ms));
  EXPECT_TRUE(std::all_of(outputs.begin(), outputs.end(), exact_zero));
  outputs.clear();
  odometry->publish(odometry_message);
  plan->publish(plan_message);
  static_cast<void>(spin_until(executor, []() { return false; }, 15ms));
  const bool early_nonzero =
      std::any_of(outputs.begin(), outputs.end(),
                  [](const geometry_msgs::msg::Twist &value) {
                    return !exact_zero(value);
                  });
  command->publish(command_message);

  // Then: no early nonzero occurs and the ready command is observable.
  EXPECT_FALSE(early_nonzero);
  EXPECT_TRUE(spin_until(
      executor,
      [&]() { return !outputs.empty() && !exact_zero(outputs.back()); }, 30ms));
  ASSERT_NE(output, nullptr);
}

TEST_F(PeriodicZeroTest, BoundsUnsafeBackupPublicationRate) {
  // Given: a matched external subscriber observing an unsafe transform node.
  auto observer = std::make_shared<rclcpp::Node>("bounded_rate_observer");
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

  // When: unsafe output is observed for a quarter second.
  static_cast<void>(spin_until(executor, []() { return false; }, 250ms));

  // Then: backup output remains positive zero and does not exceed 50 Hz.
  EXPECT_LE(outputs.size(), 13U);
  EXPECT_TRUE(std::all_of(outputs.begin(), outputs.end(), exact_zero));
}

TEST_F(PeriodicZeroTest, SpinChangesAreAppliedImmediatelyWithFreshCommand) {
  auto source = std::make_shared<rclcpp::Node>("spin_latch_source");
  std::vector<geometry_msgs::msg::Twist> outputs;
  auto output = source->create_subscription<geometry_msgs::msg::Twist>(
      "/control/chassis_cmd_vel", rclcpp::QoS(10).reliable(),
      [&outputs](const geometry_msgs::msg::Twist &message) {
        outputs.push_back(message);
      });
  auto command = source->create_publisher<geometry_msgs::msg::Twist>(
      "/control/nav_cmd_vel", rclcpp::QoS(10).reliable());
  auto odometry = source->create_publisher<nav_msgs::msg::Odometry>(
      "/localization/odometry", rclcpp::QoS(10).reliable());
  auto plan = source->create_publisher<nav_msgs::msg::Path>(
      "/local_plan", rclcpp::QoS(10).reliable());
  auto spin = source->create_publisher<example_interfaces::msg::Float32>(
      "/control/spin_cmd", rclcpp::QoS(10).reliable());
  ExternalTransformProcess transform;
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(source);
  ASSERT_TRUE(spin_until(executor, [&]() {
    return command->get_subscription_count() == 1U &&
           spin->get_subscription_count() == 1U;
  }, 500ms));

  nav_msgs::msg::Odometry odometry_message;
  odometry_message.header.frame_id = "map";
  odometry_message.child_frame_id = "base_link";
  odometry_message.pose.pose.orientation = yaw(0.0);
  nav_msgs::msg::Path plan_message;
  plan_message.header.frame_id = "map";
  plan_message.poses.resize(1U);
  plan_message.poses.front().pose.orientation = yaw(0.0);
  geometry_msgs::msg::Twist command_message;
  command_message.linear.x = 0.1;
  for (int attempt = 0; attempt < 5; ++attempt) {
    odometry->publish(odometry_message);
    plan->publish(plan_message);
    static_cast<void>(spin_until(executor, []() { return false; }, 5ms));
    command->publish(command_message);
    static_cast<void>(spin_until(executor, []() { return false; }, 5ms));
  }
  ASSERT_TRUE(spin_until(executor, [&]() {
    return std::any_of(outputs.begin(), outputs.end(),
                       [](const geometry_msgs::msg::Twist &message) {
                         return message.linear.x == 0.1 && message.angular.z == 0.0;
                       });
  }, 500ms));
  static_cast<void>(spin_until(executor, []() { return false; }, 15ms));
  outputs.clear();

  example_interfaces::msg::Float32 spin_message;
  spin_message.data = 0.5F;
  spin->publish(spin_message);
  ASSERT_TRUE(spin_until(executor, [&]() {
    return std::any_of(outputs.begin(), outputs.end(),
                       [](const geometry_msgs::msg::Twist &message) {
                         return message.angular.z == 0.5;
                       });
  }, 30ms));

  odometry->publish(odometry_message);
  plan->publish(plan_message);
  static_cast<void>(spin_until(executor, []() { return false; }, 15ms));
  command->publish(command_message);
  ASSERT_TRUE(spin_until(executor, [&]() {
    return std::any_of(outputs.begin(), outputs.end(),
                       [](const geometry_msgs::msg::Twist &message) {
                         return message.angular.z == 0.5;
                       });
  }, 100ms));
  EXPECT_DOUBLE_EQ(outputs.back().angular.z, 0.5);
  ASSERT_NE(output, nullptr);
}

TEST_F(PeriodicZeroTest, GuardIdleAndSpinHeartbeatsExpireSafely) {
  auto source = std::make_shared<rclcpp::Node>("guard_heartbeat_test");
  std::vector<geometry_msgs::msg::Twist> outputs;
  auto output = source->create_subscription<geometry_msgs::msg::Twist>(
      "/control/chassis_cmd_vel", rclcpp::QoS(10).reliable(),
      [&outputs](const geometry_msgs::msg::Twist &m) { outputs.push_back(m); });
  auto odom = source->create_publisher<nav_msgs::msg::Odometry>(
      "/localization/odometry", rclcpp::QoS(10).reliable());
  auto spin = source->create_publisher<example_interfaces::msg::Float32>(
      "/control/spin_cmd", rclcpp::QoS(10).reliable());
  auto idle = source->create_publisher<example_interfaces::msg::Bool>(
      "/control/guard_idle", rclcpp::QoS(1).reliable());
  ExternalTransformProcess transform;
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(source);
  ASSERT_TRUE(spin_until(executor, [&]() {
    return odom->get_subscription_count() && spin->get_subscription_count() &&
           idle->get_subscription_count();
  }, 500ms));
  nav_msgs::msg::Odometry o;
  o.header.frame_id = "map";
  o.child_frame_id = "base_link";
  o.pose.pose.orientation = yaw(0.0);
  example_interfaces::msg::Float32 w;
  w.data = 0.5F;
  example_interfaces::msg::Bool i;
  i.data = true;
  for (int n = 0; n < 40; ++n) {
    odom->publish(o); spin->publish(w); idle->publish(i);
    spin_until(executor, []() { return false; }, 20ms);
    if (std::any_of(outputs.begin(), outputs.end(), [](const auto &m) {
          return m.linear.x == 0.0 && m.linear.y == 0.0 && m.angular.z == 0.5;
        })) break;
  }
  ASSERT_TRUE(std::any_of(outputs.begin(), outputs.end(), [](const auto &m) {
    return m.linear.x == 0.0 && m.linear.y == 0.0 && m.angular.z == 0.5;
  }));
  // Keep odometry and idle fresh, but stop the spin heartbeat.
  outputs.clear();
  for (int n = 0; n < 18; ++n) {
    odom->publish(o); idle->publish(i);
    spin_until(executor, []() { return false; }, 20ms);
  }
  ASSERT_FALSE(outputs.empty());
  EXPECT_TRUE(exact_zero(outputs.back()));
  // Resume spin then revoke explicit stationary permission.
  spin->publish(w); odom->publish(o); idle->publish(i);
  ASSERT_TRUE(spin_until(executor, [&]() {
    return !outputs.empty() && outputs.back().angular.z == 0.5;
  }, 100ms));
  i.data = false;
  idle->publish(i);
  ASSERT_TRUE(spin_until(executor, [&]() {
    return !outputs.empty() && exact_zero(outputs.back());
  }, 100ms));
  // A lost idle heartbeat must stop, even while spin and odometry remain fresh.
  i.data = true;
  idle->publish(i); spin->publish(w); odom->publish(o);
  ASSERT_TRUE(spin_until(executor, [&]() {
    return !outputs.empty() && outputs.back().angular.z == 0.5;
  }, 100ms));
  for (int n = 0; n < 18; ++n) {
    odom->publish(o); spin->publish(w);
    spin_until(executor, []() { return false; }, 20ms);
  }
  ASSERT_FALSE(outputs.empty());
  EXPECT_TRUE(exact_zero(outputs.back()));
  ASSERT_NE(output, nullptr);
}

} // namespace
