// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#ifndef SMALL_GICP_RELOCALIZATION__GROUND_PLANARITY_HPP_
#define SMALL_GICP_RELOCALIZATION__GROUND_PLANARITY_HPP_

#include <Eigen/Geometry>

namespace small_gicp_relocalization
{

struct GroundPlanarity
{
  double height_error;  // |z of map->base - ground_z| [m]
  double tilt;          // angle between base z axis and map z axis [rad]
  bool within_limits;
};

// Checks that a registered map->base pose sits on the ground plane: height
// error and tilt must both be <= their limits.
GroundPlanarity evaluateGroundPlanarity(
  const Eigen::Isometry3d & map_to_base, double ground_z, double max_height_error,
  double max_tilt);

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__GROUND_PLANARITY_HPP_
