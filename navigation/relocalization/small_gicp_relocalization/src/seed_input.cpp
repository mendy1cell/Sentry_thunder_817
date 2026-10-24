// Copyright 2026 Lihan Chen
// Licensed under the Apache License, Version 2.0.

#include <algorithm>
#include <array>
#include <cmath>

#include "small_gicp_relocalization/small_gicp_relocalization.hpp"

namespace small_gicp_relocalization
{

void SmallGicpRelocalizationNode::seedCallback(
  const geometry_msgs::msg::TransformStamped::SharedPtr msg)
{
  if (msg->header.frame_id != map_frame_ || msg->child_frame_id != odom_frame_) {
    RCLCPP_WARN(
      this->get_logger(), "Ignoring SC++ seed with frames %s -> %s; expected %s -> %s",
      msg->header.frame_id.c_str(), msg->child_frame_id.c_str(), map_frame_.c_str(),
      odom_frame_.c_str());
    return;
  }
  const auto & transform = msg->transform;
  const std::array<double, 7> values{
    transform.translation.x, transform.translation.y, transform.translation.z, transform.rotation.x,
    transform.rotation.y,    transform.rotation.z,    transform.rotation.w};
  if (!std::all_of(
        values.begin(), values.end(), [](double value) { return std::isfinite(value); })) {
    RCLCPP_WARN(this->get_logger(), "Ignoring SC++ seed with non-finite transform values");
    return;
  }
  Eigen::Quaterniond rotation(
    transform.rotation.w, transform.rotation.x, transform.rotation.y, transform.rotation.z);
  if (rotation.norm() < 1e-12) {
    RCLCPP_WARN(this->get_logger(), "Ignoring SC++ seed with zero-norm quaternion");
    return;
  }
  rotation.normalize();
  Eigen::Isometry3d seed = Eigen::Isometry3d::Identity();
  seed.translation() << transform.translation.x, transform.translation.y, transform.translation.z;
  seed.linear() = rotation.toRotationMatrix();
  const std::int64_t stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
  std::lock_guard<std::mutex> lock(state_mutex_);
  // An older stamp never replaces a newer external seed; an internal restart
  // seed carries no external stamp and is always replaced.
  if (pending_seed_.pending() && !pending_seed_internal_ && stamp_ns < pending_seed_stamp_ns_) {
    return;
  }
  pending_seed_.set(seed);
  pending_seed_internal_ = false;
  pending_seed_stamp_ns_ = stamp_ns;
}

}  // namespace small_gicp_relocalization
