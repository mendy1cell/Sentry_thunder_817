// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include "small_gicp_relocalization/gicp_target.hpp"

#include <algorithm>
#include <cmath>

#include "small_gicp/pcl/pcl_point_traits.hpp"
#include "small_gicp/ann/kdtree_omp.hpp"
#include "small_gicp/util/downsampling_omp.hpp"
#include "small_gicp/util/normal_estimation_omp.hpp"

namespace small_gicp_relocalization
{

std::shared_ptr<const GicpTarget> buildGicpTarget(
  const pcl::PointCloud<pcl::PointXYZ> & points, float leaf_size, int num_neighbors,
  int num_threads)
{
  if (points.empty() || num_neighbors < 1) {
    return nullptr;
  }
  const int threads = std::max(1, num_threads);
  // Downsample points and convert them into pcl::PointCloud<pcl::PointCovariance>
  auto cloud = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    points, leaf_size, threads);
  if (!cloud || cloud->size() <= static_cast<std::size_t>(num_neighbors)) {
    return nullptr;
  }
  // Estimate covariances of points
  small_gicp::estimate_covariances_omp(*cloud, num_neighbors, threads);

  auto target = std::make_shared<GicpTarget>();
  target->cloud = cloud;
  // Create KdTree for target
  target->tree = std::make_shared<GicpTarget::Tree>(
    cloud, small_gicp::KdTreeBuilderOMP(threads));
  return target;
}

std::shared_ptr<const GicpTarget> buildGicpTarget(
  const std::vector<Eigen::Vector3f> & points, float leaf_size, int num_neighbors,
  int num_threads)
{
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.reserve(points.size());
  for (const Eigen::Vector3f & p : points) {
    if (std::isfinite(p.x()) && std::isfinite(p.y()) && std::isfinite(p.z())) {
      cloud.push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
    }
  }
  return buildGicpTarget(cloud, leaf_size, num_neighbors, num_threads);
}

}  // namespace small_gicp_relocalization
