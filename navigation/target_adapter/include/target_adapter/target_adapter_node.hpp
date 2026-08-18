// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// Node header for the target_adapter seam (integration plan task 6).
// Declared in a header so the gtest fixture can construct the node in an
// executor together with synthetic publishers and TF broadcasters.

#pragma once

#include <memory>
#include <string>

#include <auto_aim_interfaces/msg/target.hpp>
#include <interfaces/msg/tracker_output.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "target_adapter/target_conversion.hpp"

namespace target_adapter {

// Subscribes /tracker/target (auto_aim_interfaces/Target, header frame =
// the vision odom frame named by the publisher) and republishes it as
// /tracker/autoaim (interfaces/TrackerOutput) with the position transformed
// into child_frame via TF2. Fail-closed: any validation failure or missing
// transform suppresses the output entirely (throttled diagnostic only).
class TargetAdapterNode : public rclcpp::Node {
 public:
  explicit TargetAdapterNode(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  void target_callback(const auto_aim_interfaces::msg::Target::SharedPtr msg);

  std::string child_frame_;
  rclcpp::Duration timeout_{0, 0};
  double stale_age_sec_{0.0};

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<auto_aim_interfaces::msg::Target>::SharedPtr
      target_sub_;
  rclcpp::Publisher<interfaces::msg::TrackerOutput>::SharedPtr output_pub_;
};

}  // namespace target_adapter
