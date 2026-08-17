// Copyright 2026 Lihan Chen
// Licensed under the Apache License, Version 2.0.

#include "small_gicp_relocalization/prior_map_transform.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace small_gicp_relocalization
{

Eigen::Isometry3d parsePriorMapTransform(const std::vector<double> & values)
{
  if (values.size() != 7U) {
    throw std::invalid_argument("map_to_prior_pcd must contain 7 values");
  }
  if (!std::all_of(values.begin(), values.end(), [](double value) {return std::isfinite(value);})) {
    throw std::invalid_argument("map_to_prior_pcd values must be finite");
  }

  Eigen::Quaterniond rotation(values[6], values[3], values[4], values[5]);
  if (rotation.norm() < 1e-12) {
    throw std::invalid_argument("map_to_prior_pcd quaternion must be non-zero");
  }
  rotation.normalize();

  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.translation() << values[0], values[1], values[2];
  transform.linear() = rotation.toRotationMatrix();
  return transform;
}

void transformPriorCloudToMap(
  pcl::PointCloud<pcl::PointXYZ> & cloud, const Eigen::Isometry3d & map_to_prior_pcd)
{
  for (auto & point : cloud) {
    const Eigen::Vector3d map_point =
      map_to_prior_pcd * Eigen::Vector3d(point.x, point.y, point.z);
    point.x = static_cast<float>(map_point.x());
    point.y = static_cast<float>(map_point.y());
    point.z = static_cast<float>(map_point.z());
  }
}

}  // namespace small_gicp_relocalization
