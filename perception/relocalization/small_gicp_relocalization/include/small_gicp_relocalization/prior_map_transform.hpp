// Copyright 2026 Lihan Chen
// Licensed under the Apache License, Version 2.0.

#ifndef SMALL_GICP_RELOCALIZATION__PRIOR_MAP_TRANSFORM_HPP_
#define SMALL_GICP_RELOCALIZATION__PRIOR_MAP_TRANSFORM_HPP_

#include <vector>

#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace small_gicp_relocalization
{

Eigen::Isometry3d parsePriorMapTransform(const std::vector<double> & values);

void transformPriorCloudToMap(
  pcl::PointCloud<pcl::PointXYZ> & cloud, const Eigen::Isometry3d & map_to_prior_pcd);

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__PRIOR_MAP_TRANSFORM_HPP_
