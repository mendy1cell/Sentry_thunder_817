// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// Node-level gtest for the target_adapter fail-closed contract:
//   * exact base_link coordinates under identity / translated / rotated TF
//   * output header carries the child frame and the message stamp
//   * suppression when no TF is available (no output after N inputs)
//   * suppression of stale stamps, non-tracking targets, malformed samples
//   * fallback to the latest transform when lookup at the stamp fails
//
// All fixtures are synthetic (static/dynamic TF broadcasters + a synthetic
// Target publisher); no bag files, no hardware, no live vision stack.

#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <auto_aim_interfaces/msg/target.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <interfaces/msg/tracker_output.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include "target_adapter/target_adapter_node.hpp"

namespace {

using namespace std::chrono_literals;

constexpr const char* kVisionFrame = "vision_odom";

class TargetAdapterNodeTest : public ::testing::Test {
 protected:
  void SetUp() override {
    adapter_ = std::make_shared<target_adapter::TargetAdapterNode>();
    helper_ = std::make_shared<rclcpp::Node>("target_adapter_test_helper");
    target_pub_ = helper_->create_publisher<auto_aim_interfaces::msg::Target>(
        "/tracker/target", rclcpp::SensorDataQoS());
    output_sub_ =
        helper_->create_subscription<interfaces::msg::TrackerOutput>(
            "/tracker/autoaim", rclcpp::SensorDataQoS(),
            [this](const interfaces::msg::TrackerOutput::SharedPtr msg) {
              const std::lock_guard<std::mutex> lock(mutex_);
              outputs_.push_back(*msg);
            });
    executor_.add_node(adapter_);
    executor_.add_node(helper_);
  }

  void TearDown() override {
    executor_.remove_node(helper_);
    executor_.remove_node(adapter_);
    outputs_.clear();
  }

  static void publish_static_tf(const std::string& parent,
                                const std::string& child, double x, double y,
                                double z, double yaw) {
    auto node = std::make_shared<rclcpp::Node>("target_adapter_test_tf");
    auto broadcaster =
        std::make_shared<tf2_ros::StaticTransformBroadcaster>(node);
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = node->now();
    transform.header.frame_id = parent;
    transform.child_frame_id = child;
    transform.transform.translation.x = x;
    transform.transform.translation.y = y;
    transform.transform.translation.z = z;
    transform.transform.rotation.z = std::sin(yaw / 2.0);
    transform.transform.rotation.w = std::cos(yaw / 2.0);
    broadcaster->sendTransform(transform);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.spin_some();
    std::this_thread::sleep_for(100ms);
    executor.spin_some();
  }

  auto_aim_interfaces::msg::Target make_target(
      bool tracking = true, const std::string& frame = kVisionFrame,
      std::int64_t age_ns = 0, double x = 1.0, double y = 2.0,
      double z = 0.5) const {
    auto_aim_interfaces::msg::Target msg;
    msg.header.stamp = helper_->now();
    if (age_ns > 0) {
      const rclcpp::Time stamp(msg.header.stamp);
      msg.header.stamp = rclcpp::Time(stamp.nanoseconds() - age_ns);
    }
    msg.header.frame_id = frame;
    msg.tracking = tracking;
    msg.id = "3";
    msg.position.x = x;
    msg.position.y = y;
    msg.position.z = z;
    return msg;
  }

  void publish(const auto_aim_interfaces::msg::Target& msg) {
    target_pub_->publish(msg);
    spin_for(50ms);
  }

  void spin_for(const std::chrono::milliseconds duration) {
    const auto deadline = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some();
      std::this_thread::sleep_for(10ms);
    }
  }

  bool wait_for_output(std::size_t count = 1,
                       std::chrono::milliseconds timeout = 5000ms) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some();
      {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (outputs_.size() >= count) {
          return true;
        }
      }
      std::this_thread::sleep_for(10ms);
    }
    return false;
  }

  std::vector<interfaces::msg::TrackerOutput> outputs() const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return outputs_;
  }

  std::shared_ptr<target_adapter::TargetAdapterNode> adapter_;
  std::shared_ptr<rclcpp::Node> helper_;
  rclcpp::Publisher<auto_aim_interfaces::msg::Target>::SharedPtr target_pub_;
  rclcpp::Subscription<interfaces::msg::TrackerOutput>::SharedPtr output_sub_;
  rclcpp::executors::SingleThreadedExecutor executor_;

 private:
  mutable std::mutex mutex_;
  std::vector<interfaces::msg::TrackerOutput> outputs_;
};

TEST_F(TargetAdapterNodeTest, IdentityTfYieldsExactBaseLinkCoordinates) {
  publish_static_tf("base_link", kVisionFrame, 0.0, 0.0, 0.0, 0.0);
  const auto target = make_target();
  publish(target);
  ASSERT_TRUE(wait_for_output()) << "adapter produced no output";
  const auto output = outputs().front();
  ASSERT_EQ(output.targets.size(), 1U);
  EXPECT_EQ(output.header.frame_id, "base_link");
  EXPECT_EQ(output.header.stamp, target.header.stamp);
  EXPECT_EQ(output.tracker_id, "3");
  EXPECT_EQ(output.targets.front().id, "3");
  EXPECT_NEAR(output.targets.front().position.x, 1.0, 1e-9);
  EXPECT_NEAR(output.targets.front().position.y, 2.0, 1e-9);
  EXPECT_NEAR(output.targets.front().position.z, 0.5, 1e-9);
}

TEST_F(TargetAdapterNodeTest, TranslatedTfYieldsShiftedCoordinates) {
  // Broadcast pose of vision_odom in base_link: p_base = p_vision + (2,-1,.25)
  publish_static_tf("base_link", kVisionFrame, 2.0, -1.0, 0.25, 0.0);
  publish(make_target());
  ASSERT_TRUE(wait_for_output());
  const auto position = outputs().front().targets.front().position;
  EXPECT_NEAR(position.x, 3.0, 1e-9);
  EXPECT_NEAR(position.y, 1.0, 1e-9);
  EXPECT_NEAR(position.z, 0.75, 1e-9);
}

TEST_F(TargetAdapterNodeTest, RotatedTfYieldsRotatedCoordinates) {
  // Pose of vision_odom in base_link: translation (2, -1, 0.25), +90 deg yaw.
  // p_base = R(+90) * (1, 2, 0.5) + (2, -1, 0.25) = (0, 0, 0.75).
  publish_static_tf("base_link", kVisionFrame, 2.0, -1.0, 0.25,
                    M_PI / 2.0);
  publish(make_target());
  ASSERT_TRUE(wait_for_output());
  const auto position = outputs().front().targets.front().position;
  EXPECT_NEAR(position.x, 0.0, 1e-9);
  EXPECT_NEAR(position.y, 0.0, 1e-9);
  EXPECT_NEAR(position.z, 0.75, 1e-9);
}

TEST_F(TargetAdapterNodeTest, SuppressesAllTargetsWhenTfUnavailable) {
  // No TF broadcaster at all: N inputs must yield zero outputs (fail-closed,
  // no stale targets) and the node must stay alive.
  for (int i = 0; i < 10; ++i) {
    publish(make_target());
  }
  spin_for(500ms);
  EXPECT_TRUE(outputs().empty());
  // The node is still functional: publish TF, then one target -> output.
  publish_static_tf("base_link", kVisionFrame, 0.0, 0.0, 0.0, 0.0);
  publish(make_target());
  EXPECT_TRUE(wait_for_output());
}

TEST_F(TargetAdapterNodeTest, SuppressesStaleStampedTargets) {
  publish_static_tf("base_link", kVisionFrame, 0.0, 0.0, 0.0, 0.0);
  // Default stale_age_sec is 1.0 s; a 10 s old stamp must be suppressed.
  publish(make_target(true, kVisionFrame, 10'000'000'000LL));
  spin_for(500ms);
  EXPECT_TRUE(outputs().empty());
}

TEST_F(TargetAdapterNodeTest, SuppressesNotTrackingTargets) {
  publish_static_tf("base_link", kVisionFrame, 0.0, 0.0, 0.0, 0.0);
  publish(make_target(false));
  spin_for(500ms);
  EXPECT_TRUE(outputs().empty());
}

TEST_F(TargetAdapterNodeTest, SuppressesMalformedTargetsAndSurvives) {
  publish_static_tf("base_link", kVisionFrame, 0.0, 0.0, 0.0, 0.0);
  auto empty_frame = make_target();
  empty_frame.header.frame_id.clear();
  publish(empty_frame);

  auto nan_position = make_target();
  nan_position.position.x = std::nan("");
  publish(nan_position);

  spin_for(500ms);
  EXPECT_TRUE(outputs().empty());
  // A well-formed target afterwards still converts (no crash, no latch).
  publish(make_target());
  EXPECT_TRUE(wait_for_output());
}

TEST_F(TargetAdapterNodeTest, FallsBackToLatestTransformWhenStampTooOldForTf) {
  // Dynamic (non-static) TF only exists from now on; a target stamped 0.5 s
  // ago (within the 1.0 s stale age, so validation passes) cannot be
  // transformed at its stamp because the buffer holds no TF that old, so the
  // adapter must try the latest transform and still publish.
  auto tf_node = std::make_shared<rclcpp::Node>("target_adapter_test_tf_dyn");
  auto broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(tf_node);
  executor_.add_node(tf_node);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "base_link";
  transform.child_frame_id = kVisionFrame;
  transform.transform.rotation.w = 1.0;
  for (int i = 0; i < 5; ++i) {
    transform.header.stamp = tf_node->now();
    broadcaster->sendTransform(transform);
    spin_for(50ms);
  }
  const auto target = make_target(true, kVisionFrame, 500'000'000LL);
  publish(target);
  EXPECT_TRUE(wait_for_output());
  executor_.remove_node(tf_node);
}

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
