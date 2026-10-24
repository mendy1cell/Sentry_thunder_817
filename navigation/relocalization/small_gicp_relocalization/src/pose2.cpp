// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include "small_gicp_relocalization/pose2.hpp"

#include <cmath>
#include <limits>

namespace small_gicp_relocalization
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
}

double wrapAngle(double angle)
{
  if (!std::isfinite(angle)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  // remainder() returns a value in [-pi, pi] and is exact for large inputs.
  return std::remainder(angle, 2.0 * kPi);
}

double yawOf(const Eigen::Isometry3d & pose)
{
  const Eigen::Matrix3d r = pose.linear();
  return std::atan2(r(1, 0), r(0, 0));
}

Pose2 fromIsometry(const Eigen::Isometry3d & pose)
{
  return Pose2{pose.translation().x(), pose.translation().y(), yawOf(pose)};
}

Eigen::Isometry3d toIsometry(const Pose2 & pose, double z)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translation() << pose.x, pose.y, z;
  t.linear() = Eigen::AngleAxisd(pose.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return t;
}

Eigen::Isometry3d applyPlanarPose(const Pose2 & pose, const Eigen::Isometry3d & reference)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  const double dyaw = wrapAngle(pose.yaw - yawOf(reference));
  t.linear() =
    Eigen::AngleAxisd(dyaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() * reference.linear();
  t.translation() << pose.x, pose.y, reference.translation().z();
  return t;
}

Eigen::Vector3d toVector(const Pose2 & pose)
{
  return Eigen::Vector3d(pose.x, pose.y, pose.yaw);
}

Pose2 fromVector(const Eigen::Vector3d & v)
{
  return Pose2{v.x(), v.y(), v.z()};
}

}  // namespace small_gicp_relocalization
