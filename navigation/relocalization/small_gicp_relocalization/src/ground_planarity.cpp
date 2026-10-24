// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include "small_gicp_relocalization/ground_planarity.hpp"

#include <algorithm>
#include <cmath>

namespace small_gicp_relocalization
{

GroundPlanarity evaluateGroundPlanarity(
  const Eigen::Isometry3d & map_to_base, double ground_z, double max_height_error,
  double max_tilt)
{
  GroundPlanarity result;
  result.height_error = std::abs(map_to_base.translation().z() - ground_z);
  result.tilt = std::acos(std::clamp(map_to_base.rotation()(2, 2), -1.0, 1.0));
  result.within_limits = result.height_error <= max_height_error && result.tilt <= max_tilt;
  return result;
}

}  // namespace small_gicp_relocalization
