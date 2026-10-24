// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#ifndef SMALL_GICP_RELOCALIZATION__BUNDLE_BUILDER_HPP_
#define SMALL_GICP_RELOCALIZATION__BUNDLE_BUILDER_HPP_

#include <cstddef>
#include <optional>
#include <vector>

#include <Eigen/Core>

#include "small_gicp_relocalization/map_bundle.hpp"
#include "small_gicp_relocalization/scan_context.hpp"

namespace small_gicp_relocalization
{

// Offline generation of a MapBundle from a prior map cloud (pure code; the
// build_map_bundle tool is a thin PCL / CLI wrapper around it).
//
// The input cloud must already be gravity aligned (z up, the floor roughly
// horizontal); leveling a tilted map is out of scope.

// Average one point per voxel (centroid). Output order is deterministic
// (sorted by voxel). voxel <= 0 returns the input.
std::vector<Eigen::Vector3f> voxelDownsampleCentroid(
  const std::vector<Eigen::Vector3f> & points, double voxel);

// Keep the highest point of every voxel (used for scans, because the
// descriptor stores max heights). Deterministic order. voxel <= 0 returns the
// input.
std::vector<Eigen::Vector3f> voxelDownsampleTop(
  const std::vector<Eigen::Vector3f> & points, double voxel);

// Ground height estimate: the dominant peak of the z histogram within
// `window` metres above the 1st percentile of z (so a few low outliers and
// the upper structure do not matter), refined by the median of the points
// within 0.1 m of the peak. Throws std::invalid_argument for an empty cloud.
double estimateGroundZ(
  const std::vector<Eigen::Vector3f> & points, double bin = 0.05, double window = 1.0);

// 2D bucket index over a point cloud whose z is the height above ground.
class ScanCloud
{
public:
  ScanCloud(std::vector<Eigen::Vector3f> points, double cell_size);

  const std::vector<Eigen::Vector3f> & points() const {return points_;}

  // Appends the indices of all points within `radius` of `center` (planar).
  void collectInRadius(
    const Eigen::Vector2d & center, double radius, std::vector<int> & out) const;

  // Number of points within `radius` of `center` with z in [z_min, z_max].
  std::size_t countInRadius(
    const Eigen::Vector2d & center, double radius, double z_min, double z_max) const;

private:
  std::vector<Eigen::Vector3f> points_;
  double cell_size_;
  double min_x_{0.0};
  double min_y_{0.0};
  int nx_{0};
  int ny_{0};
  std::vector<int> cell_start_;
  std::vector<int> cell_points_;
};

struct VirtualScanParams
{
  ScanContextParams scan_context;
  // Lidar height above ground [m]; used by the visibility test.
  double sensor_height{0.66};
  // Number of azimuth bins of the visibility test.
  int azimuth_bins{360};
  // A point can only be occluded by points nearer by more than
  // range_margin + range_margin_ratio * range [m]; this keeps surfaces seen at
  // a grazing angle (their range varies within one bin) from hiding themselves.
  double range_margin{0.3};
  double range_margin_ratio{0.1};
  // Every point occludes like a disc of this half width perpendicular to the
  // ray: it is also entered into the neighbouring azimuth bins it covers
  // (+-atan(half_width / range)). This closes the holes of sparse clouds.
  double occluder_half_width{0.2};
};

// Virtual scan of `cloud` (z = height above ground) as seen from the ground
// position `position` with a yaw-0 (map frame) heading: points within
// max_radius and above min_height, relative to `position` (x, y planar offset,
// z height above ground), after visibility culling.
//
// Visibility culling (approximation, 2.5D horizon test): per azimuth bin the
// points are processed by increasing range and a point is dropped when a
// nearer point of the same bin (see range_margin) is seen under a higher
// elevation angle from the sensor at sensor_height, i.e. when
// (z - sensor_height) / range is below the maximum of that quantity over the
// nearer points. Points are splatted over the bins they cover (see
// occluder_half_width), so a sparse wall still hides what is behind it. Low obstacles therefore do not hide high walls behind them,
// while tall near obstacles hide everything behind them in their bin. Points
// are treated as opaque samples (no surface reconstruction), floor points are
// ignored (they cannot occlude anything above ground).
std::vector<Eigen::Vector3f> generateVirtualScan(
  const ScanCloud & cloud, const Eigen::Vector2d & position, const VirtualScanParams & params);

struct BundleBuildParams
{
  ScanContextParams scan_context;
  // Ground height in the input cloud; unset: estimateGroundZ().
  std::optional<double> ground_z;
  // Keyframe grid spacing [m].
  double step{1.5};
  // Voxel size of the scan cloud (highest point per voxel) [m]; <= 0 off.
  double scan_voxel{0.4};
  double sensor_height{0.66};
  // Lateral augmentation: augment_count descriptors per keyframe at
  // augmentOffset(i, augment_offset).
  double augment_offset{2.0};
  int augment_count{3};
  // A position is kept only if no point with height in
  // [obstacle_min_height, obstacle_max_height] is within clearance_radius ...
  double clearance_radius{0.4};
  double obstacle_min_height{0.1};
  double obstacle_max_height{0.8};
  // ... and at least min_ground_points points with |height| <= ground_band
  // lie within ground_support_radius.
  double ground_band{0.1};
  double ground_support_radius{0.6};
  int min_ground_points{3};
  int azimuth_bins{360};
  double range_margin{0.3};
  double range_margin_ratio{0.1};
};

struct BundleBuildStats
{
  double ground_z{0.0};
  bool ground_z_estimated{false};
  Eigen::Vector2d bounds_min{Eigen::Vector2d::Zero()};
  Eigen::Vector2d bounds_max{Eigen::Vector2d::Zero()};
  std::size_t input_points{0};
  std::size_t scan_points{0};
  std::size_t grid_positions{0};
  std::size_t rejected_no_ground{0};
  std::size_t rejected_obstacle{0};
  std::size_t keyframes{0};
  // Augmented positions that were not free and reuse the centre descriptor.
  std::size_t augment_fallbacks{0};
  double descriptor_seconds{0.0};
};

// Builds the bundle (without map_pcd_path, the caller owns map.pcd). `points`
// are in the original map coordinates. Deterministic; the descriptor
// generation runs in parallel (OpenMP) without changing the result. Throws
// std::invalid_argument on invalid parameters, an empty cloud, or when no
// keyframe survives the free-space checks.
MapBundle generateBundleFromCloud(
  const std::vector<Eigen::Vector3f> & points, const BundleBuildParams & params,
  BundleBuildStats * stats = nullptr);

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__BUNDLE_BUILDER_HPP_
