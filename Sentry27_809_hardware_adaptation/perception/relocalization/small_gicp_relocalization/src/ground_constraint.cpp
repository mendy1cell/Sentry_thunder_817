// Copyright 2026 Lihan Chen
// Licensed under the Apache License, Version 2.0.

#include "small_gicp_relocalization/ground_constraint.hpp"

#include <cmath>

namespace small_gicp_relocalization
{

Eigen::Isometry3d constrainMapToOdomToGround(
  const Eigen::Isometry3d & map_to_odom, const Eigen::Isometry3d & odom_to_base, double ground_z)
{
  const Eigen::Isometry3d map_to_base = map_to_odom * odom_to_base;
  const double yaw = std::atan2(map_to_base.rotation()(1, 0), map_to_base.rotation()(0, 0));

  Eigen::Isometry3d grounded_map_to_base = Eigen::Isometry3d::Identity();
  grounded_map_to_base.translation() << map_to_base.translation().x(),
    map_to_base.translation().y(), ground_z;
  grounded_map_to_base.linear() =
    Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  return grounded_map_to_base * odom_to_base.inverse();
}

bool correctionWithinPlanarLimits(
  const Eigen::Isometry3d & reference, const Eigen::Isometry3d & candidate,
  double max_translation, double max_yaw)
{
  const Eigen::Isometry3d correction = reference.inverse() * candidate;
  const double translation = correction.translation().head<2>().norm();
  const double yaw = std::abs(
    std::atan2(correction.rotation()(1, 0), correction.rotation()(0, 0)));
  return translation <= max_translation && yaw <= max_yaw;
}

}  // namespace small_gicp_relocalization
