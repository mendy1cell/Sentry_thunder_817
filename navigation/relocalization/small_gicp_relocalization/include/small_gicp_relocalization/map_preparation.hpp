// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#ifndef SMALL_GICP_RELOCALIZATION__MAP_PREPARATION_HPP_
#define SMALL_GICP_RELOCALIZATION__MAP_PREPARATION_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace small_gicp_relocalization
{

// On-site map preparation (pure code; the prepare_map tool is a thin PCL / CLI
// wrapper around it). Turns the raw LIO map saved during a mapping run
// (frame: the LIO start pose, i.e. base_link at the start = origin) into the
// prior map used for tracking and for the map bundle:
//
//   finite filter -> voxel downsample -> floor plane (RANSAC + least squares)
//   -> leveling about the origin -> field frame alignment -> z crop relative
//   to the floor -> radius outlier removal.

struct FloorEstimationParams
{
  // Histogram of the dominant low z peak (see estimateGroundZ).
  double histogram_bin{0.05};
  double histogram_window{1.0};
  // RANSAC runs on the points within +-band of that peak [m]. A tilted floor
  // spreads over many metres of z, the band keeps a strip of it.
  double band{0.5};
  int ransac_iterations{400};
  // Point to plane distance that counts as floor [m].
  double inlier_threshold{0.05};
  // Candidate planes tilted more than this from horizontal are skipped, so
  // wall slices of the band cannot win [rad] (20 deg).
  double max_candidate_tilt_rad{0.3490658503988659};
  // Minimum 2 * area of a sample triangle [m^2]; smaller ones give a noisy
  // normal.
  double min_sample_cross{0.5};
  // RANSAC scores a regular subsample of at most this many band points.
  std::size_t max_ransac_points{30000};
  // Least squares refinement: refit on all points within the threshold.
  int refine_iterations{10};
  std::uint64_t seed{42};
  // The floor must be found: at least this many inliers and share of the cloud.
  std::size_t min_inliers{500};
  double min_inlier_fraction{0.05};
};

struct FloorPlane
{
  // Unit normal, pointing up (z > 0). The plane is {p : normal.p == offset}.
  Eigen::Vector3d normal{Eigen::Vector3d::UnitZ()};
  double offset{0.0};
  std::size_t inliers{0};
  double inlier_fraction{0.0};
  // RMS point to plane distance of the inliers [m].
  double rms{0.0};
  // Angle between the normal and +z [rad].
  double tilt_rad{0.0};
};

// Dominant floor plane of the cloud. Deterministic (seeded). Throws
// std::invalid_argument for invalid parameters or an empty cloud and
// std::runtime_error when no floor is found (too few inliers).
FloorPlane estimateFloorPlane(
  const std::vector<Eigen::Vector3f> & points, const FloorEstimationParams & params = {});

// Rotation R with R * floor_normal = +z that leaves the heading of an
// identity base pose unchanged: R is the minimal rotation (about a horizontal
// axis) followed by a rotation about z that makes the yaw of R zero. Applied
// about the map origin, the origin and the start heading are preserved.
Eigen::Matrix3d levelingRotation(const Eigen::Vector3d & floor_normal);

// Keeps the points that have at least `min_neighbors` other points within
// `radius` (voxel hash, order preserving). radius <= 0 or min_neighbors <= 0
// keeps everything. `removed` receives the number of dropped points.
std::vector<Eigen::Vector3f> removeRadiusOutliers(
  const std::vector<Eigen::Vector3f> & points, double radius, int min_neighbors,
  std::size_t * removed = nullptr);

struct MapPreparationParams
{
  FloorEstimationParams floor;
  // The floor tilt above which the map is rejected [rad] (10 deg): the LIO
  // frame is gravity aligned, a bigger tilt means a bad map.
  double max_tilt_rad{0.17453292519943295};
  // Crop relative to the floor after leveling [m].
  double z_min{-0.3};
  double z_max{4.0};
  // Voxel size (centroid) applied first; <= 0 off [m].
  double voxel{0.05};
  // Radius outlier removal on the voxelized cloud; radius <= 0 off.
  double outlier_radius{0.3};
  int outlier_min_neighbors{3};
  // Where the mapping run started in the desired map frame: x, y [m], yaw
  // [rad]. The LIO origin is moved there. (0, 0, 0) keeps the LIO start frame.
  double start_x{0.0};
  double start_y{0.0};
  double start_yaw{0.0};
};

struct MapPreparationCounts
{
  std::size_t input{0};
  std::size_t finite{0};
  std::size_t voxelized{0};
  std::size_t cropped{0};   // removed by the z crop
  std::size_t outliers{0};  // removed by the radius outlier filter
  std::size_t output{0};
};

struct MapPreparationTimings
{
  double floor_seconds{0.0};
  double transform_seconds{0.0};
  double filter_seconds{0.0};  // z crop + outlier removal
  double total_seconds{0.0};
};

struct PreparedMap
{
  std::vector<Eigen::Vector3f> points;
  // raw -> prepared: leveling about the origin, then the start pose.
  Eigen::Isometry3d transform{Eigen::Isometry3d::Identity()};
  // Floor found in the raw cloud.
  FloorPlane floor;
  // Floor height in the prepared frame (horizontal after leveling) [m].
  double floor_z{0.0};
  // Tilt that was corrected [rad] (== floor.tilt_rad).
  double tilt_corrected_rad{0.0};
  MapPreparationCounts counts;
  MapPreparationTimings timings;
};

// Runs the whole preparation. Throws std::invalid_argument for invalid
// parameters or an input without finite points, and std::runtime_error with a
// clear message when the floor is not found or its tilt exceeds max_tilt_rad.
PreparedMap prepareMap(
  const std::vector<Eigen::Vector3f> & raw, const MapPreparationParams & params = {});

// Roll, pitch, yaw (ZYX, R = Rz(yaw) Ry(pitch) Rx(roll)) of a rotation.
Eigen::Vector3d rollPitchYaw(const Eigen::Matrix3d & rotation);

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__MAP_PREPARATION_HPP_
