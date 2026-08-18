// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// Pure conversion core for the target_adapter seam (integration plan task 6).
// Kept free of rclcpp dependencies so fixture-exact transform math and
// fail-closed validation are testable without a ROS graph.

#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

namespace target_adapter {

// Why a target sample was suppressed. The adapter never publishes a target
// it cannot faithfully express in child_frame (fail-closed contract).
enum class RejectionReason {
  not_tracking,        // tracker itself reports the target is not confirmed
  empty_frame,         // header.frame_id empty: the source frame is unknowable
  non_finite_position, // NaN/Inf coordinate would poison the fusion node
  stale_stamp,         // message older than the configured stale age
};

// Validated view of one auto_aim_interfaces/msg/Target.
struct TargetSample {
  bool tracking{false};
  std::string frame_id;
  std::int64_t stamp_ns{0};
  std::string id;
  geometry_msgs::msg::Point position;
};

// Returns the rejection reason, or nullopt when the sample may be converted.
// A stamp in the future is accepted (tolerates small clock skew); only
// messages older than stale_age_sec are rejected as stale.
std::optional<RejectionReason> validate_sample(
    const TargetSample& sample, std::int64_t now_ns, double stale_age_sec);

// Transforms one point under a geometry_msgs TransformStamped with tf2
// doTransform semantics (p' = R * p + t). No TF lookup happens here.
geometry_msgs::msg::Point transform_point(
    const geometry_msgs::msg::Point& point,
    const geometry_msgs::msg::TransformStamped& transform);

// Stable name for diagnostics (used in node log messages and tests).
const char* rejection_reason_name(RejectionReason reason);

}  // namespace target_adapter
