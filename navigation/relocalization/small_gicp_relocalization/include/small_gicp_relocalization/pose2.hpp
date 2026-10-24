// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#ifndef SMALL_GICP_RELOCALIZATION__POSE2_HPP_
#define SMALL_GICP_RELOCALIZATION__POSE2_HPP_

#include <Eigen/Geometry>

namespace small_gicp_relocalization
{

// Planar pose (x, y, yaw) of the map->odom transform, expressed in the map
// frame. Covariance and information matrices that go with it are 3x3 and
// ordered (x, y, yaw). yaw is in [-pi, pi] after wrapAngle().
struct Pose2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

// Wraps an angle to [-pi, pi]. Non-finite input is returned as NaN.
double wrapAngle(double angle);

// Heading of an isometry: atan2(R(1,0), R(0,0)), i.e. the rotation about the
// z axis of the projected x axis. Well defined for small roll and pitch.
double yawOf(const Eigen::Isometry3d & pose);

// Projects a 3D isometry to (x, y, yaw).
Pose2 fromIsometry(const Eigen::Isometry3d & pose);

// Pure planar isometry at height `z` (roll = pitch = 0).
Eigen::Isometry3d toIsometry(const Pose2 & pose, double z = 0.0);

// Replaces the planar part of `reference` by `pose` and keeps its height and
// tilt: translation = (pose.x, pose.y, reference z) and rotation =
// Rz(pose.yaw - yawOf(reference)) * reference.linear(). fromIsometry() of the
// result equals `pose` (yaw modulo 2*pi).
Eigen::Isometry3d applyPlanarPose(const Pose2 & pose, const Eigen::Isometry3d & reference);

Eigen::Vector3d toVector(const Pose2 & pose);
Pose2 fromVector(const Eigen::Vector3d & v);

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__POSE2_HPP_
