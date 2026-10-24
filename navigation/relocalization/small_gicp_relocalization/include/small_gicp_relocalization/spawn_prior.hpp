// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#ifndef SMALL_GICP_RELOCALIZATION__SPAWN_PRIOR_HPP_
#define SMALL_GICP_RELOCALIZATION__SPAWN_PRIOR_HPP_

#include <string>
#include <vector>

#include <Eigen/Geometry>

namespace small_gicp_relocalization
{

// Builds the map->base pose of the configured spawn point. `side` selects
// `red` or `blue`, each [x, y, yaw] in the map frame; z is `ground_z` and the
// base is upright. Throws std::invalid_argument for an unknown side, a wrong
// array size or non-finite values.
Eigen::Isometry3d spawnPriorMapToBase(
  const std::string & side, const std::vector<double> & red, const std::vector<double> & blue,
  double ground_z);

// Converts a map->base pose into the map->odom seed, given the current
// base->odom transform (inverse of odom->base_link). Shared by the
// /initialpose handler and the spawn prior.
Eigen::Isometry3d mapToOdomFromBasePose(
  const Eigen::Isometry3d & map_to_base, const Eigen::Isometry3d & base_to_odom);

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__SPAWN_PRIOR_HPP_
