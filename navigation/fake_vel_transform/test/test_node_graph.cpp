// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <gtest/gtest.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>

#include "fake_vel_transform/fake_vel_transform.hpp"

namespace {
using namespace std::chrono_literals;

rclcpp::NodeOptions bench_options() {
  return rclcpp::NodeOptions().parameter_overrides(
      {rclcpp::Parameter("mode", "bench_loopback"),
       rclcpp::Parameter("map_frame", "map"),
       rclcpp::Parameter("base_frame", "base_link"),
       rclcpp::Parameter("max_linear", 1.0),
       rclcpp::Parameter("max_angular", 2.0),
       rclcpp::Parameter("command_timeout", 0.05),
       rclcpp::Parameter("reference_timeout", 0.08),
       rclcpp::Parameter("static_spin", 0.0),
       rclcpp::Parameter("forward_input_angular_z", true),
       rclcpp::Parameter("plan_heading_rotation", true),
       rclcpp::Parameter("use_sim_time", false)});
}

template <typename Predicate>
bool spin_until(rclcpp::executors::SingleThreadedExecutor &executor,
                Predicate predicate, const std::chrono::milliseconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(1ms);
  }
  return false;
}

bool exact_zero(const geometry_msgs::msg::Twist &message) {
  const std::array<double, 6> values{message.linear.x,  message.linear.y,
                                     message.linear.z,  message.angular.x,
                                     message.angular.y, message.angular.z};
  for (const double value : values) {
    if (value != 0.0 || std::signbit(value)) {
      return false;
    }
  }
  return true;
}

geometry_msgs::msg::Quaternion yaw(const double angle) {
  geometry_msgs::msg::Quaternion result;
  result.z = std::sin(angle / 2.0);
  result.w = std::cos(angle / 2.0);
  return result;
}

class NodeGraphTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(NodeGraphTest, RejectsInvalidHardwareAndDuplicateBeforePublisher) {
  // Given: the blocked production profile and one valid bench owner.
  auto hardware_options = rclcpp::NodeOptions().parameter_overrides(
      {rclcpp::Parameter("mode", "hardware_smoke"),
       rclcpp::Parameter("profile_path", FAKE_VEL_CURRENT_PROFILE_PATH),
       rclcpp::Parameter("use_sim_time", false)});
  EXPECT_THROW(std::make_shared<fake_vel_transform::FakeVelTransformNode>(
                   hardware_options),
               std::runtime_error);
  auto probe = std::make_shared<rclcpp::Node>("publisher_probe");
  EXPECT_EQ(probe->count_publishers("/control/chassis_cmd_vel"), 0U);
  for (const auto mode : {"", "unknown", "disabled"}) {
    const auto rejected_options = rclcpp::NodeOptions().parameter_overrides(
        {rclcpp::Parameter("mode", mode),
         rclcpp::Parameter("use_sim_time", false)});
    EXPECT_THROW(std::make_shared<fake_vel_transform::FakeVelTransformNode>(
                     rejected_options),
                 std::runtime_error);
  }
  auto first = std::make_shared<fake_vel_transform::FakeVelTransformNode>(
      bench_options());

  // When: a second actual node requests the same process ownership.
  EXPECT_THROW(std::make_shared<fake_vel_transform::FakeVelTransformNode>(
                   bench_options()),
               std::runtime_error);

  // Then: only the valid owner created a chassis command publisher.
  EXPECT_EQ(first->count_publishers("/control/chassis_cmd_vel"), 1U);
}

TEST_F(NodeGraphTest, PublishesBoundedTransformAndZerosOnStaleOrFault) {
  // Given: real ROS endpoints and a sole bench transform owner.
  auto source = std::make_shared<rclcpp::Node>("test_command_source");
  std::vector<geometry_msgs::msg::Twist> outputs;
  auto output_subscription =
      source->create_subscription<geometry_msgs::msg::Twist>(
          "/control/chassis_cmd_vel", rclcpp::QoS(10).reliable(),
          [&outputs](const geometry_msgs::msg::Twist &message) {
            outputs.push_back(message);
          });
  auto node = std::make_shared<fake_vel_transform::FakeVelTransformNode>(
      bench_options());
  auto command = source->create_publisher<geometry_msgs::msg::Twist>(
      "/control/nav_cmd_vel", rclcpp::QoS(10).reliable());
  auto odometry = source->create_publisher<nav_msgs::msg::Odometry>(
      "/localization/odometry", rclcpp::QoS(10).reliable());
  auto plan = source->create_publisher<nav_msgs::msg::Path>(
      "/local_plan", rclcpp::QoS(10).reliable());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(source);
  executor.add_node(node);
  ASSERT_TRUE(spin_until(
      executor,
      [&]() {
        return command->get_subscription_count() == 1U &&
               odometry->get_subscription_count() == 1U &&
               plan->get_subscription_count() == 1U;
      },
      500ms));
  ASSERT_TRUE(spin_until(
      executor,
      [&]() { return !outputs.empty() && exact_zero(outputs.back()); }, 50ms));
  const auto before_command = outputs.size();

  // When: valid references and a command traverse the live graph.
  nav_msgs::msg::Odometry odometry_message;
  odometry_message.header.frame_id = "map";
  odometry_message.child_frame_id = "base_link";
  odometry_message.pose.pose.orientation = yaw(0.0);
  nav_msgs::msg::Path plan_message;
  plan_message.header.frame_id = "map";
  plan_message.poses.resize(4U);
  plan_message.poses[1].pose.orientation = yaw(1.5707963267948966);
  geometry_msgs::msg::Twist command_message;
  command_message.linear.x = 2.0;
  command_message.angular.z = 3.0;
  odometry->publish(odometry_message);
  plan->publish(plan_message);
  static_cast<void>(spin_until(executor, []() { return false; }, 5ms));
  command->publish(command_message);
  ASSERT_TRUE(spin_until(
      executor,
      [&]() {
        return std::any_of(
            outputs.begin() + static_cast<std::ptrdiff_t>(before_command),
            outputs.end(),
            [](const auto &output) { return !exact_zero(output); });
      },
      500ms));
  const auto transformed = *std::find_if(
      outputs.begin() + static_cast<std::ptrdiff_t>(before_command),
      outputs.end(), [](const auto &output) { return !exact_zero(output); });
  const auto stale_started = std::chrono::steady_clock::now();
  ASSERT_TRUE(spin_until(
      executor, [&]() { return exact_zero(outputs.back()); }, 100ms));
  const auto stale_elapsed = std::chrono::steady_clock::now() - stale_started;

  // Then: graph ownership, bounds, stale zero, and invalid-frame zero are
  // exact.
  EXPECT_EQ(
      node->get_publishers_info_by_topic("/control/chassis_cmd_vel").size(),
      1U);
  EXPECT_EQ(node->get_publishers_info_by_topic("/control/chassis_cmd_vel")
                .front()
                .node_name(),
            "fake_vel_transform");
  EXPECT_EQ(
      node->get_subscriptions_info_by_topic("/control/nav_cmd_vel").size(), 1U);
  EXPECT_EQ(node->get_publishers_info_by_topic("/control/nav_cmd_vel")
                .front()
                .node_name(),
            "test_command_source");
  EXPECT_TRUE(node->get_publishers_info_by_topic("/tf").empty());
  EXPECT_TRUE(exact_zero(outputs.front()));
  EXPECT_NEAR(transformed.linear.x, 0.0, 1e-12);
  EXPECT_NEAR(transformed.linear.y, 1.0, 1e-12);
  EXPECT_DOUBLE_EQ(transformed.angular.z, 2.0);
  EXPECT_TRUE(exact_zero(outputs.back()));
  EXPECT_LE(stale_elapsed, 75ms);

  odometry->publish(odometry_message);
  plan->publish(plan_message);
  static_cast<void>(spin_until(executor, []() { return false; }, 5ms));
  command->publish(command_message);
  const auto recovery_count = outputs.size();
  ASSERT_TRUE(spin_until(
      executor,
      [&]() {
        return outputs.size() > recovery_count && !exact_zero(outputs.back());
      },
      100ms));
  plan_message.header.frame_id = "odom";
  const auto frame_fault_count = outputs.size();
  plan->publish(plan_message);
  ASSERT_TRUE(spin_until(
      executor,
      [&]() {
        return outputs.size() > frame_fault_count && exact_zero(outputs.back());
      },
      50ms));

  plan_message.header.frame_id = "map";
  plan_message.poses[1].pose.orientation = yaw(1.5707963267948966);
  odometry->publish(odometry_message);
  plan->publish(plan_message);
  static_cast<void>(spin_until(executor, []() { return false; }, 5ms));
  command->publish(command_message);
  const auto quaternion_recovery_count = outputs.size();
  ASSERT_TRUE(spin_until(
      executor,
      [&]() {
        return outputs.size() > quaternion_recovery_count &&
               !exact_zero(outputs.back());
      },
      100ms));
  geometry_msgs::msg::Quaternion invalid_orientation;
  invalid_orientation.x = 0.0;
  invalid_orientation.y = 0.0;
  invalid_orientation.z = 0.0;
  invalid_orientation.w = 0.0;
  plan_message.poses[1].pose.orientation = invalid_orientation;
  const auto quaternion_fault_count = outputs.size();
  plan->publish(plan_message);
  EXPECT_TRUE(spin_until(
      executor,
      [&]() {
        return outputs.size() > quaternion_fault_count &&
               exact_zero(outputs.back());
      },
      50ms));
  ASSERT_NE(output_subscription, nullptr);
}

TEST_F(NodeGraphTest, DefaultPassthroughMovesWithoutLocalPlanPublisher) {
  // Given: the default node (no plan_heading_rotation override) and no
  // /local_plan publisher anywhere in the graph, as on the real car.
  auto overrides = bench_options().parameter_overrides();
  overrides.erase(
      std::remove_if(overrides.begin(), overrides.end(),
                     [](const rclcpp::Parameter &parameter) {
                       return parameter.get_name() == "plan_heading_rotation";
                     }),
      overrides.end());
  auto source = std::make_shared<rclcpp::Node>("test_command_source");
  std::vector<geometry_msgs::msg::Twist> outputs;
  auto output_subscription =
      source->create_subscription<geometry_msgs::msg::Twist>(
          "/control/chassis_cmd_vel", rclcpp::QoS(10).reliable(),
          [&outputs](const geometry_msgs::msg::Twist &message) {
            outputs.push_back(message);
          });
  auto node = std::make_shared<fake_vel_transform::FakeVelTransformNode>(
      rclcpp::NodeOptions().parameter_overrides(overrides));
  auto command = source->create_publisher<geometry_msgs::msg::Twist>(
      "/control/nav_cmd_vel", rclcpp::QoS(10).reliable());
  auto odometry = source->create_publisher<nav_msgs::msg::Odometry>(
      "/localization/odometry", rclcpp::QoS(10).reliable());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(source);
  executor.add_node(node);
  ASSERT_TRUE(spin_until(
      executor,
      [&]() {
        return command->get_subscription_count() == 1U &&
               odometry->get_subscription_count() == 1U;
      },
      500ms));

  // When: a base_link command arrives with the robot at an arbitrary yaw.
  nav_msgs::msg::Odometry odometry_message;
  odometry_message.header.frame_id = "map";
  odometry_message.child_frame_id = "base_link";
  odometry_message.pose.pose.orientation = yaw(2.0);
  geometry_msgs::msg::Twist command_message;
  command_message.linear.x = 0.3;
  command_message.linear.y = -0.4;
  odometry->publish(odometry_message);
  static_cast<void>(spin_until(executor, []() { return false; }, 5ms));
  const auto before_command = outputs.size();
  command->publish(command_message);
  ASSERT_TRUE(spin_until(
      executor,
      [&]() {
        return std::any_of(
            outputs.begin() + static_cast<std::ptrdiff_t>(before_command),
            outputs.end(),
            [](const auto &output) { return !exact_zero(output); });
      },
      500ms));
  const auto moved = *std::find_if(
      outputs.begin() + static_cast<std::ptrdiff_t>(before_command),
      outputs.end(), [](const auto &output) { return !exact_zero(output); });

  // Then: the node does not subscribe to /local_plan, the command is passed
  // through unrotated, and a stale command still zeros the chassis.
  EXPECT_TRUE(node->get_subscriptions_info_by_topic("/local_plan").empty());
  EXPECT_NEAR(moved.linear.x, 0.3, 1e-12);
  EXPECT_NEAR(moved.linear.y, -0.4, 1e-12);
  EXPECT_TRUE(spin_until(
      executor, [&]() { return exact_zero(outputs.back()); }, 100ms));
  ASSERT_NE(output_subscription, nullptr);
}

} // namespace
