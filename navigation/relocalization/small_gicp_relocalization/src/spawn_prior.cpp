// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include "small_gicp_relocalization/spawn_prior.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace small_gicp_relocalization
{

Eigen::Isometry3d spawnPriorMapToBase(
  const std::string & side, const std::vector<double> & red, const std::vector<double> & blue,
  double ground_z)
{
  if (side != "red" && side != "blue") {
    throw std::invalid_argument("spawn_prior.side must be \"red\" or \"blue\", got: " + side);
  }
  const std::vector<double> & xyyaw = side == "red" ? red : blue;
  if (xyyaw.size() != 3U) {
    throw std::invalid_argument("spawn_prior." + side + " must be [x, y, yaw]");
  }
  if (!std::all_of(xyyaw.begin(), xyyaw.end(), [](double v) {return std::isfinite(v);}) ||
    !std::isfinite(ground_z))
  {
    throw std::invalid_argument("spawn_prior." + side + " contains non-finite values");
  }
  Eigen::Isometry3d map_to_base = Eigen::Isometry3d::Identity();
  map_to_base.translation() << xyyaw[0], xyyaw[1], ground_z;
  map_to_base.linear() = Eigen::AngleAxisd(xyyaw[2], Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return map_to_base;
}

Eigen::Isometry3d mapToOdomFromBasePose(
  const Eigen::Isometry3d & map_to_base, const Eigen::Isometry3d & base_to_odom)
{
  return map_to_base * base_to_odom;
}

}  // namespace small_gicp_relocalization
