// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include "target_adapter/target_adapter_node.hpp"

#include <memory>

#include <interfaces/msg/global_target.hpp>
#include <tf2/exceptions.h>

namespace target_adapter {

TargetAdapterNode::TargetAdapterNode(const rclcpp::NodeOptions& options)
    : Node("target_adapter", options) {
  child_frame_ =
      this->declare_parameter<std::string>("child_frame", "base_link");
  timeout_ = rclcpp::Duration::from_seconds(
      this->declare_parameter<double>("timeout_sec", 0.05));
  stale_age_sec_ = this->declare_parameter<double>("stale_age_sec", 1.0);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  target_sub_ = this->create_subscription<auto_aim_interfaces::msg::Target>(
      "/tracker/target", rclcpp::SensorDataQoS(),
      std::bind(&TargetAdapterNode::target_callback, this,
                std::placeholders::_1));
  output_pub_ = this->create_publisher<interfaces::msg::TrackerOutput>(
      "/tracker/autoaim", rclcpp::SensorDataQoS());
}

void TargetAdapterNode::target_callback(
    const auto_aim_interfaces::msg::Target::SharedPtr msg) {
  const TargetSample sample{
      msg->tracking, msg->header.frame_id,
      static_cast<std::int64_t>(msg->header.stamp.sec) * 1'000'000'000LL +
          msg->header.stamp.nanosec,
      msg->id, msg->position};

  const auto rejection =
      validate_sample(sample, this->now().nanoseconds(), stale_age_sec_);
  if (rejection.has_value()) {
    switch (*rejection) {
      case RejectionReason::not_tracking:
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "target suppressed: not_tracking id=%s",
                             msg->id.c_str());
        break;
      case RejectionReason::empty_frame:
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 2000,
            "target suppressed: empty_frame id=%s", msg->id.c_str());
        break;
      case RejectionReason::non_finite_position:
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 2000,
            "target suppressed: non_finite_position id=%s",
            msg->id.c_str());
        break;
      case RejectionReason::stale_stamp:
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 2000,
            "target suppressed: stale_stamp id=%s age=%.3fs",
            msg->id.c_str(),
            this->now().seconds() -
                rclcpp::Time(msg->header.stamp).seconds());
        break;
    }
    return;
  }

  geometry_msgs::msg::TransformStamped transform;
  try {
    transform = tf_buffer_->lookupTransform(
        child_frame_, msg->header.frame_id,
        rclcpp::Time(sample.stamp_ns, RCL_ROS_TIME), timeout_);
  } catch (const tf2::TransformException& stamp_error) {
    try {
      transform = tf_buffer_->lookupTransform(
          child_frame_, msg->header.frame_id,
          rclcpp::Time(0, 0, RCL_ROS_TIME), timeout_);
    } catch (const tf2::TransformException& latest_error) {
      RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 2000,
          "target suppressed: no transform %s <- %s (stamp: %s, latest: %s)",
          child_frame_.c_str(), msg->header.frame_id.c_str(),
          stamp_error.what(), latest_error.what());
      return;
    }
  }

  interfaces::msg::TrackerOutput output;
  output.header.stamp = msg->header.stamp;
  output.header.frame_id = child_frame_;
  output.tracker_id = msg->id;
  interfaces::msg::GlobalTarget target;
  target.id = msg->id;
  target.position = transform_point(msg->position, transform);
  output.targets.push_back(target);
  output_pub_->publish(output);
}

}  // namespace target_adapter
