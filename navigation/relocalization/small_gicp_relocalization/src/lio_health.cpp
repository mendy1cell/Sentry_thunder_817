// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.
// Modified 2026 Thunder Team

#include "small_gicp_relocalization/lio_health.hpp"

#include <algorithm>
#include <cmath>

#include "small_gicp_relocalization/pose2.hpp"

namespace small_gicp_relocalization
{

namespace
{

double rotationAngle(const Eigen::Isometry3d & pose)
{
  return Eigen::AngleAxisd(pose.linear()).angle();
}

bool isIdentity(const Eigen::Isometry3d & pose, double eps)
{
  return pose.translation().norm() <= eps && std::abs(rotationAngle(pose)) <= eps;
}

}  // namespace

LioHealth::LioHealth(const LioHealthParams & params)
: params_(params)
{
  params_.velocity_confirm_samples = std::max(1, params_.velocity_confirm_samples);
}

void LioHealth::reset()
{
  has_sample_ = false;
  window_.clear();
  exceed_count_ = 0;
  window_speed_ = 0.0;
  window_yaw_rate_ = 0.0;
  motion_ = LioMotion();
}

void LioHealth::restartHistory(double time_s, const Eigen::Isometry3d & pose)
{
  window_.clear();
  const double yaw = yawOf(pose);
  window_.push_back(Entry{time_s, pose.translation(), yaw});
  exceed_count_ = 0;
  window_speed_ = 0.0;
  window_yaw_rate_ = 0.0;
  last_t_ = time_s;
  last_pose_ = pose;
  last_yaw_ = yaw;
  has_sample_ = true;
}

LioEvent LioHealth::addSample(double time_s, const Eigen::Isometry3d & odom_to_base)
{
  if (!std::isfinite(time_s) || !odom_to_base.matrix().allFinite()) {
    return LioEvent::kDivergence;
  }
  if (!has_sample_) {
    restartHistory(time_s, odom_to_base);
    return LioEvent::kNone;
  }

  const double dt = time_s - last_t_;
  if (dt < -params_.time_backwards_tolerance_s) {
    ++restart_count_;
    restartHistory(time_s, odom_to_base);
    return LioEvent::kRestart;
  }
  if (dt <= 0.0) {
    return LioEvent::kNone;  // duplicate or marginally reordered stamp
  }

  const Eigen::Vector3d p = odom_to_base.translation();
  const double prev_dist = last_pose_.translation().norm();
  const bool origin_jump =
    p.norm() < params_.restart_origin_radius && prev_dist > params_.restart_min_prev_distance;
  const bool prev_not_identity =
    last_pose_.translation().norm() > params_.identity_reset_min_prev ||
    std::abs(rotationAngle(last_pose_)) > params_.identity_reset_min_prev;
  const bool identity_reset =
    isIdentity(odom_to_base, params_.identity_epsilon) && prev_not_identity;
  if (origin_jump || identity_reset) {
    ++restart_count_;
    restartHistory(time_s, odom_to_base);
    return LioEvent::kRestart;
  }

  // Motion accumulation, skipping implausible steps.
  const double yaw = yawOf(odom_to_base);
  const double step_yaw = wrapAngle(yaw - last_yaw_);
  const double step_dist = std::hypot(p.x() - last_pose_.translation().x(),
      p.y() - last_pose_.translation().y());
  motion_.dt_s += dt;
  if (step_dist / dt <= params_.max_linear_speed) {
    motion_.distance_m += step_dist;
  }
  if (std::abs(step_yaw) / dt <= params_.max_yaw_rate) {
    motion_.dyaw_rad += std::abs(step_yaw);
  }

  // Sliding window; keep at least the previous sample as reference.
  const double yaw_unwrapped = window_.back().yaw_unwrapped + step_yaw;
  window_.push_back(Entry{time_s, p, yaw_unwrapped});
  while (window_.size() > 2 && time_s - window_[1].t >= params_.velocity_window_s) {
    window_.pop_front();
  }
  last_t_ = time_s;
  last_pose_ = odom_to_base;
  last_yaw_ = yaw;

  const Entry & ref = window_.front();
  const double span = time_s - ref.t;
  if (span < params_.velocity_min_span_s) {
    exceed_count_ = 0;
    return LioEvent::kNone;
  }
  window_speed_ = (p - ref.p).norm() / span;
  window_yaw_rate_ = std::abs(yaw_unwrapped - ref.yaw_unwrapped) / span;
  const bool exceed =
    window_speed_ > params_.max_linear_speed || window_yaw_rate_ > params_.max_yaw_rate;
  exceed_count_ = exceed ? exceed_count_ + 1 : 0;
  if (exceed && exceed_count_ == params_.velocity_confirm_samples) {
    return LioEvent::kVelocityFault;
  }
  return LioEvent::kNone;
}

LioEvent LioHealth::forceRestart(double time_s, const Eigen::Isometry3d & odom_to_base)
{
  if (!std::isfinite(time_s) || !odom_to_base.matrix().allFinite()) {
    return LioEvent::kDivergence;
  }
  ++restart_count_;
  restartHistory(time_s, odom_to_base);
  return LioEvent::kRestart;
}

bool LioHealth::isStale(double now_s) const
{
  return !has_sample_ || (now_s - last_t_) > params_.stale_timeout_s;
}

bool LioHealth::velocityFaultActive() const
{
  return exceed_count_ >= params_.velocity_confirm_samples;
}

LioMotion LioHealth::consumeMotion()
{
  const LioMotion out = motion_;
  motion_ = LioMotion();
  return out;
}

Eigen::Isometry3d restartRecoverySeed(
  const Eigen::Isometry3d & last_trusted_map_to_base, const Eigen::Isometry3d & new_odom_to_base)
{
  return last_trusted_map_to_base * new_odom_to_base.inverse();
}

}  // namespace small_gicp_relocalization
