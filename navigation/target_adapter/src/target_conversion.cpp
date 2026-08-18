// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include "target_adapter/target_conversion.hpp"

#include <cmath>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>

namespace target_adapter {

std::optional<RejectionReason> validate_sample(const TargetSample& sample,
                                               std::int64_t now_ns,
                                               double stale_age_sec) {
  if (!sample.tracking) {
    return RejectionReason::not_tracking;
  }
  if (sample.frame_id.empty()) {
    return RejectionReason::empty_frame;
  }
  if (!std::isfinite(sample.position.x) ||
      !std::isfinite(sample.position.y) ||
      !std::isfinite(sample.position.z)) {
    return RejectionReason::non_finite_position;
  }
  const double age_seconds =
      static_cast<double>(now_ns - sample.stamp_ns) / 1e9;
  if (age_seconds > stale_age_sec) {
    return RejectionReason::stale_stamp;
  }
  return std::nullopt;
}

geometry_msgs::msg::Point transform_point(
    const geometry_msgs::msg::Point& point,
    const geometry_msgs::msg::TransformStamped& transform) {
  const tf2::Vector3 translation(transform.transform.translation.x,
                                 transform.transform.translation.y,
                                 transform.transform.translation.z);
  const tf2::Quaternion rotation(
      transform.transform.rotation.x, transform.transform.rotation.y,
      transform.transform.rotation.z, transform.transform.rotation.w);
  const tf2::Transform pose(tf2::Matrix3x3(rotation), translation);
  const tf2::Vector3 transformed =
      pose * tf2::Vector3(point.x, point.y, point.z);

  geometry_msgs::msg::Point result;
  result.x = transformed.x();
  result.y = transformed.y();
  result.z = transformed.z();
  return result;
}

const char* rejection_reason_name(RejectionReason reason) {
  switch (reason) {
    case RejectionReason::not_tracking:
      return "not_tracking";
    case RejectionReason::empty_frame:
      return "empty_frame";
    case RejectionReason::non_finite_position:
      return "non_finite_position";
    case RejectionReason::stale_stamp:
      return "stale_stamp";
  }
  return "unknown";
}

}  // namespace target_adapter
