// Copyright 2026 Lihan Chen
// Licensed under the Apache License, Version 2.0.

#ifndef SMALL_GICP_RELOCALIZATION__GROUND_CONSTRAINT_HPP_
#define SMALL_GICP_RELOCALIZATION__GROUND_CONSTRAINT_HPP_

#include <Eigen/Geometry>

namespace small_gicp_relocalization
{

Eigen::Isometry3d constrainMapToOdomToGround(
  const Eigen::Isometry3d & map_to_odom, const Eigen::Isometry3d & odom_to_base,
  double ground_z);

bool correctionWithinPlanarLimits(
  const Eigen::Isometry3d & reference, const Eigen::Isometry3d & candidate,
  double max_translation, double max_yaw);

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__GROUND_CONSTRAINT_HPP_
