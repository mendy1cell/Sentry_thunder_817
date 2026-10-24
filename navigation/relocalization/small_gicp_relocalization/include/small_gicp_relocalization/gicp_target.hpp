// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#ifndef SMALL_GICP_RELOCALIZATION__GICP_TARGET_HPP_
#define SMALL_GICP_RELOCALIZATION__GICP_TARGET_HPP_

#include <memory>
#include <vector>

#include <Eigen/Core>

#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "small_gicp/ann/kdtree_omp.hpp"
#include "small_gicp/pcl/pcl_point.hpp"

namespace small_gicp_relocalization
{

// Registration target of the GICP: the voxel-sampled map with point
// covariances and its KD-tree. Immutable once built, so it can be shared by
// any number of threads and swapped as a whole (std::shared_ptr<const>).
struct GicpTarget
{
  using Cloud = pcl::PointCloud<pcl::PointCovariance>;
  using Tree = small_gicp::KdTree<Cloud>;

  std::shared_ptr<Cloud> cloud;
  std::shared_ptr<Tree> tree;

  std::size_t size() const {return cloud ? cloud->size() : 0U;}
};

// Voxel sampling (centroids, `leaf_size`), covariance estimation from
// `num_neighbors` neighbours and the KD-tree, with `num_threads` OpenMP
// threads: the one path of the prior map load and of the self map rebuild.
// Returns nullptr when the input has no usable points: nothing, or fewer
// than `num_neighbors` + 1 voxels (covariances are meaningless then).
std::shared_ptr<const GicpTarget> buildGicpTarget(
  const pcl::PointCloud<pcl::PointXYZ> & points, float leaf_size, int num_neighbors,
  int num_threads);

// Same for points in a std::vector (non-finite points are skipped).
std::shared_ptr<const GicpTarget> buildGicpTarget(
  const std::vector<Eigen::Vector3f> & points, float leaf_size, int num_neighbors,
  int num_threads);

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__GICP_TARGET_HPP_
