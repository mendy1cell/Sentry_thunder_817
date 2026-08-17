// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// bench_reference_source: synthetic reference fixture for the fake_vel_transform
// command chain. Publishes an identity odometry (map -> base_link) and a
// straight 4+ pose Path (map) at a fixed rate so the nonzero chassis path is
// exercisable in bench_loopback and, opt-in, in hardware_smoke.
//
// Parameters:
//   rate_hz         double, default 20.0  (must be >= 10.0, finite, <= 1000.0)
//   odom_frame      string, default "map"       odometry header.frame_id
//   base_frame      string, default "base_link" odometry child_frame_id
//   plan_frame      string, default "map"       path header.frame_id
//   path_pose_count int,    default 4           path pose count (must be >= 4)
//
// The odometry orientation is identity (w=1) and every path pose carries an
// identity orientation, so fake_vel_transform's plan_reference_index selects a
// valid quarter-path pose and the emitted chassis command is the forward
// component of the command (no rotation).

#include <chrono>
#include <cmath>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>

namespace {

class BenchReferenceSource : public rclcpp::Node {
public:
  BenchReferenceSource() : Node("bench_reference_source") {
    rate_hz_ = this->declare_parameter<double>("rate_hz", 20.0);
    odom_frame_ = this->declare_parameter<std::string>("odom_frame", "map");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
    plan_frame_ = this->declare_parameter<std::string>("plan_frame", "map");
    path_pose_count_ = this->declare_parameter<int>("path_pose_count", 4);
    if (!std::isfinite(rate_hz_) || rate_hz_ < 10.0 || rate_hz_ > 1000.0) {
      throw std::runtime_error(
          "bench_reference_source: rate_hz must be finite and in [10.0, 1000.0]");
    }
    if (path_pose_count_ < 4) {
      throw std::runtime_error(
          "bench_reference_source: path_pose_count must be >= 4");
    }
    if (odom_frame_.empty() || base_frame_.empty() || plan_frame_.empty()) {
      throw std::runtime_error(
          "bench_reference_source: frames must be non-empty");
    }
    odometry_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>(
        "/localization/odometry", rclcpp::QoS(10).reliable());
    plan_publisher_ = this->create_publisher<nav_msgs::msg::Path>(
        "/local_plan", rclcpp::QoS(10).reliable());
    timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / rate_hz_)),
        [this]() { this->publish_references(); });
    // Publish once immediately so the fixture never waits for external input
    // before producing its first reference (stale-state hardening).
    this->publish_references();
  }

private:
  void publish_references() {
    const auto stamp = this->now();

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    // Identity orientation: zero yaw, matching the identity path poses below.
    odom.pose.pose.orientation.w = 1.0;

    nav_msgs::msg::Path path;
    path.header.stamp = stamp;
    path.header.frame_id = plan_frame_;
    path.poses.reserve(static_cast<std::size_t>(path_pose_count_));
    for (int i = 0; i < path_pose_count_; ++i) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header.stamp = stamp;
      pose.header.frame_id = plan_frame_;
      pose.pose.orientation.w = 1.0;
      path.poses.push_back(pose);
    }

    odometry_publisher_->publish(odom);
    plan_publisher_->publish(path);
  }

  double rate_hz_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string plan_frame_;
  int path_pose_count_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr plan_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BenchReferenceSource>());
  rclcpp::shutdown();
  return 0;
}
