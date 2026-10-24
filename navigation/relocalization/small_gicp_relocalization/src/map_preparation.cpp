// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include "small_gicp_relocalization/map_preparation.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>

#include <Eigen/Eigenvalues>

#include "small_gicp_relocalization/bundle_builder.hpp"

namespace small_gicp_relocalization
{

namespace
{

constexpr double kRadToDeg = 57.29577951308232;

using Clock = std::chrono::steady_clock;

double secondsSince(const Clock::time_point & start)
{
  return std::chrono::duration<double>(Clock::now() - start).count();
}

bool finitePoint(const Eigen::Vector3f & p)
{
  return std::isfinite(p.x()) && std::isfinite(p.y()) && std::isfinite(p.z());
}

void requirePositive(double value, const char * name)
{
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument(std::string(name) + " must be positive and finite");
  }
}

void validate(const FloorEstimationParams & p)
{
  requirePositive(p.histogram_bin, "floor.histogram_bin");
  requirePositive(p.histogram_window, "floor.histogram_window");
  requirePositive(p.band, "floor.band");
  requirePositive(p.inlier_threshold, "floor.inlier_threshold");
  requirePositive(p.min_sample_cross, "floor.min_sample_cross");
  if (p.ransac_iterations < 1) {
    throw std::invalid_argument("floor.ransac_iterations must be >= 1");
  }
  if (p.refine_iterations < 0) {
    throw std::invalid_argument("floor.refine_iterations must be >= 0");
  }
  if (p.max_ransac_points < 3) {
    throw std::invalid_argument("floor.max_ransac_points must be >= 3");
  }
  if (!std::isfinite(p.max_candidate_tilt_rad) || p.max_candidate_tilt_rad <= 0.0 ||
    p.max_candidate_tilt_rad >= 1.5707963267948966)
  {
    throw std::invalid_argument("floor.max_candidate_tilt_rad must be in (0, pi/2)");
  }
  if (!std::isfinite(p.min_inlier_fraction) || p.min_inlier_fraction < 0.0 ||
    p.min_inlier_fraction > 1.0)
  {
    throw std::invalid_argument("floor.min_inlier_fraction must be in [0, 1]");
  }
}

void validate(const MapPreparationParams & p)
{
  validate(p.floor);
  if (!std::isfinite(p.max_tilt_rad) || p.max_tilt_rad <= 0.0 ||
    p.max_tilt_rad >= 1.5707963267948966)
  {
    throw std::invalid_argument("max_tilt must be in (0, 90) degrees");
  }
  if (!std::isfinite(p.z_min) || !std::isfinite(p.z_max) || !(p.z_min < p.z_max)) {
    throw std::invalid_argument("z_min must be below z_max (both finite)");
  }
  if (!std::isfinite(p.voxel) || p.voxel < 0.0) {
    throw std::invalid_argument("voxel must be >= 0 and finite");
  }
  if (!std::isfinite(p.outlier_radius) || p.outlier_radius < 0.0) {
    throw std::invalid_argument("outlier_radius must be >= 0 and finite");
  }
  if (p.outlier_min_neighbors < 0) {
    throw std::invalid_argument("outlier_min_neighbors must be >= 0");
  }
  if (!std::isfinite(p.start_x) || !std::isfinite(p.start_y) || !std::isfinite(p.start_yaw)) {
    throw std::invalid_argument("start pose must be finite");
  }
}

// Total least squares plane through the points with |n.p - d| < threshold of
// the given plane. Returns false with fewer than 3 inliers.
bool refitPlane(
  const std::vector<Eigen::Vector3f> & points, const Eigen::Vector3d & normal, double offset,
  double threshold, Eigen::Vector3d & new_normal, double & new_offset, std::size_t & count,
  double & rms)
{
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  count = 0;
  for (const auto & p : points) {
    const Eigen::Vector3d q = p.cast<double>();
    if (std::abs(normal.dot(q) - offset) < threshold) {
      sum += q;
      ++count;
    }
  }
  if (count < 3) {
    return false;
  }
  const Eigen::Vector3d mean = sum / static_cast<double>(count);
  Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
  for (const auto & p : points) {
    const Eigen::Vector3d q = p.cast<double>();
    if (std::abs(normal.dot(q) - offset) < threshold) {
      const Eigen::Vector3d d = q - mean;
      cov.noalias() += d * d.transpose();
    }
  }
  cov /= static_cast<double>(count);
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(cov);
  new_normal = solver.eigenvectors().col(0).normalized();  // smallest eigenvalue first
  if (new_normal.z() < 0.0) {
    new_normal = -new_normal;
  }
  new_offset = new_normal.dot(mean);
  rms = std::sqrt(std::max(0.0, solver.eigenvalues()(0)));
  return true;
}

}  // namespace

FloorPlane estimateFloorPlane(
  const std::vector<Eigen::Vector3f> & points, const FloorEstimationParams & params)
{
  validate(params);
  std::vector<Eigen::Vector3f> finite;
  finite.reserve(points.size());
  for (const auto & p : points) {
    if (finitePoint(p)) {
      finite.push_back(p);
    }
  }
  if (finite.empty()) {
    throw std::invalid_argument("cannot estimate the floor of an empty cloud");
  }

  // Dominant low z peak -> band of candidate floor points.
  const double peak = estimateGroundZ(finite, params.histogram_bin, params.histogram_window);
  std::vector<std::size_t> band;
  for (std::size_t i = 0; i < finite.size(); ++i) {
    if (std::abs(static_cast<double>(finite[i].z()) - peak) <= params.band) {
      band.push_back(i);
    }
  }
  if (band.size() < 3) {
    throw std::runtime_error("no floor found: too few points near the lowest dense z level");
  }
  const std::size_t stride = (band.size() + params.max_ransac_points - 1) / params.max_ransac_points;
  std::vector<Eigen::Vector3d> sample;
  sample.reserve(band.size() / stride + 1);
  for (std::size_t i = 0; i < band.size(); i += stride) {
    sample.push_back(finite[band[i]].cast<double>());
  }

  // RANSAC: seeded, so the result is reproducible. The index is taken as
  // rng() % n (not std::uniform_int_distribution, whose output differs
  // between standard libraries).
  std::mt19937_64 rng(params.seed);
  const double min_nz = std::cos(params.max_candidate_tilt_rad);
  Eigen::Vector3d best_normal = Eigen::Vector3d::UnitZ();
  double best_offset = 0.0;
  std::size_t best_count = 0;
  for (int it = 0; it < params.ransac_iterations; ++it) {
    const std::size_t i0 = rng() % sample.size();
    const std::size_t i1 = rng() % sample.size();
    const std::size_t i2 = rng() % sample.size();
    if (i0 == i1 || i1 == i2 || i0 == i2) {
      continue;
    }
    Eigen::Vector3d n = (sample[i1] - sample[i0]).cross(sample[i2] - sample[i0]);
    const double cross_norm = n.norm();
    if (!(cross_norm >= params.min_sample_cross)) {
      continue;
    }
    n /= cross_norm;
    if (n.z() < 0.0) {
      n = -n;
    }
    if (n.z() < min_nz) {
      continue;
    }
    const double d = n.dot(sample[i0]);
    std::size_t count = 0;
    for (const auto & q : sample) {
      if (std::abs(n.dot(q) - d) < params.inlier_threshold) {
        ++count;
      }
    }
    if (count > best_count) {
      best_count = count;
      best_normal = n;
      best_offset = d;
    }
  }
  if (best_count < 3) {
    throw std::runtime_error("no floor found: RANSAC did not find a near-horizontal plane");
  }

  // Least squares on the inliers of the WHOLE cloud, repeated until stable
  // (the band only holds a strip of a tilted floor).
  FloorPlane plane;
  plane.normal = best_normal;
  plane.offset = best_offset;
  for (int it = 0; it < std::max(1, params.refine_iterations); ++it) {
    Eigen::Vector3d n;
    double d = 0.0;
    std::size_t count = 0;
    double rms = 0.0;
    if (!refitPlane(finite, plane.normal, plane.offset, params.inlier_threshold, n, d, count, rms)) {
      throw std::runtime_error("no floor found: the refined plane lost its inliers");
    }
    const double change = std::acos(std::clamp(n.dot(plane.normal), -1.0, 1.0));
    plane.normal = n;
    plane.offset = d;
    plane.inliers = count;
    plane.rms = rms;
    if (change < 1e-6 && it > 0) {
      break;
    }
  }
  // Inlier count and RMS of the final plane.
  {
    std::size_t count = 0;
    double sum_sq = 0.0;
    for (const auto & p : finite) {
      const double r = plane.normal.dot(p.cast<double>()) - plane.offset;
      if (std::abs(r) < params.inlier_threshold) {
        ++count;
        sum_sq += r * r;
      }
    }
    plane.inliers = count;
    plane.rms = count > 0 ? std::sqrt(sum_sq / static_cast<double>(count)) : 0.0;
  }
  plane.inlier_fraction = static_cast<double>(plane.inliers) / static_cast<double>(finite.size());
  plane.tilt_rad = std::acos(std::clamp(plane.normal.z(), -1.0, 1.0));
  if (plane.inliers < params.min_inliers || plane.inlier_fraction < params.min_inlier_fraction) {
    throw std::runtime_error(
            "no floor found: the best plane has only " + std::to_string(plane.inliers) +
            " inliers (" + std::to_string(100.0 * plane.inlier_fraction) +
            " % of the cloud); the map needs a visible floor");
  }
  return plane;
}

Eigen::Matrix3d levelingRotation(const Eigen::Vector3d & floor_normal)
{
  const Eigen::Vector3d n = floor_normal.normalized();
  const Eigen::Matrix3d minimal =
    Eigen::Quaterniond::FromTwoVectors(n, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const double yaw = std::atan2(minimal(1, 0), minimal(0, 0));
  const Eigen::Matrix3d undo_yaw = Eigen::AngleAxisd(-yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return undo_yaw * minimal;
}

Eigen::Vector3d rollPitchYaw(const Eigen::Matrix3d & r)
{
  const double yaw = std::atan2(r(1, 0), r(0, 0));
  const double pitch = -std::asin(std::clamp(r(2, 0), -1.0, 1.0));
  const double roll = std::atan2(r(2, 1), r(2, 2));
  return Eigen::Vector3d(roll, pitch, yaw);
}

std::vector<Eigen::Vector3f> removeRadiusOutliers(
  const std::vector<Eigen::Vector3f> & points, double radius, int min_neighbors,
  std::size_t * removed)
{
  if (removed != nullptr) {
    *removed = 0;
  }
  if (!(radius > 0.0) || min_neighbors <= 0 || points.empty()) {
    return points;
  }
  if (!std::isfinite(radius)) {
    throw std::invalid_argument("outlier radius must be finite");
  }
  constexpr std::int64_t kOffset = std::int64_t{1} << 20;
  constexpr std::int64_t kLimit = kOffset - 2;
  const auto pack = [](std::int64_t ix, std::int64_t iy, std::int64_t iz) {
      return (static_cast<std::uint64_t>(ix + kOffset) << 42) |
             (static_cast<std::uint64_t>(iy + kOffset) << 21) |
             static_cast<std::uint64_t>(iz + kOffset);
    };

  std::vector<std::int64_t> cell(points.size() * 3U);
  std::vector<std::uint64_t> keys(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    for (int k = 0; k < 3; ++k) {
      const double c = std::floor(static_cast<double>(points[i][k]) / radius);
      if (!(std::abs(c) < static_cast<double>(kLimit))) {
        throw std::runtime_error("map extent is too large for the outlier radius");
      }
      cell[3U * i + static_cast<std::size_t>(k)] = static_cast<std::int64_t>(c);
    }
    keys[i] = pack(cell[3U * i], cell[3U * i + 1U], cell[3U * i + 2U]);
  }
  std::vector<std::uint32_t> order(points.size());
  for (std::size_t i = 0; i < order.size(); ++i) {
    order[i] = static_cast<std::uint32_t>(i);
  }
  std::sort(
    order.begin(), order.end(), [&keys](std::uint32_t a, std::uint32_t b) {
      return keys[a] != keys[b] ? keys[a] < keys[b] : a < b;
    });
  // key -> [begin, end) in `order`
  std::unordered_map<std::uint64_t, std::pair<std::uint32_t, std::uint32_t>> table;
  table.reserve(points.size() / 4U + 16U);
  for (std::size_t i = 0; i < order.size();) {
    std::size_t j = i;
    while (j < order.size() && keys[order[j]] == keys[order[i]]) {
      ++j;
    }
    table.emplace(
      keys[order[i]],
      std::make_pair(static_cast<std::uint32_t>(i), static_cast<std::uint32_t>(j)));
    i = j;
  }

  const double radius_sq = radius * radius;
  std::vector<char> keep(points.size(), 0);
#pragma omp parallel for schedule(static)
  for (std::int64_t i = 0; i < static_cast<std::int64_t>(points.size()); ++i) {
    const std::size_t ui = static_cast<std::size_t>(i);
    const Eigen::Vector3d p = points[ui].cast<double>();
    int found = 0;
    for (int dx = -1; dx <= 1 && found < min_neighbors; ++dx) {
      for (int dy = -1; dy <= 1 && found < min_neighbors; ++dy) {
        for (int dz = -1; dz <= 1 && found < min_neighbors; ++dz) {
          const auto it = table.find(
            pack(cell[3U * ui] + dx, cell[3U * ui + 1U] + dy, cell[3U * ui + 2U] + dz));
          if (it == table.end()) {
            continue;
          }
          for (std::uint32_t s = it->second.first; s < it->second.second; ++s) {
            const std::uint32_t other = order[s];
            if (other == ui) {
              continue;
            }
            if ((points[other].cast<double>() - p).squaredNorm() <= radius_sq) {
              if (++found >= min_neighbors) {
                break;
              }
            }
          }
        }
      }
    }
    keep[ui] = found >= min_neighbors ? 1 : 0;
  }

  std::vector<Eigen::Vector3f> out;
  out.reserve(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (keep[i] != 0) {
      out.push_back(points[i]);
    }
  }
  if (removed != nullptr) {
    *removed = points.size() - out.size();
  }
  return out;
}

PreparedMap prepareMap(const std::vector<Eigen::Vector3f> & raw, const MapPreparationParams & params)
{
  validate(params);
  const auto t_total = Clock::now();
  PreparedMap result;
  result.counts.input = raw.size();

  std::vector<Eigen::Vector3f> points;
  points.reserve(raw.size());
  for (const auto & p : raw) {
    if (finitePoint(p)) {
      points.push_back(p);
    }
  }
  result.counts.finite = points.size();
  if (points.empty()) {
    throw std::invalid_argument("the input map has no finite points");
  }
  points = voxelDownsampleCentroid(points, params.voxel);
  result.counts.voxelized = points.size();

  // Floor and tilt.
  auto t = Clock::now();
  result.floor = estimateFloorPlane(points, params.floor);
  result.timings.floor_seconds = secondsSince(t);
  result.tilt_corrected_rad = result.floor.tilt_rad;
  if (result.floor.tilt_rad > params.max_tilt_rad) {
    throw std::runtime_error(
            "the floor is tilted " + std::to_string(result.floor.tilt_rad * kRadToDeg) +
            " deg, more than the allowed " + std::to_string(params.max_tilt_rad * kRadToDeg) +
            " deg: the LIO frame should already be gravity aligned, so this is a bad map (check "
            "the IMU gravity initialisation / fix_gravity_direction) or the floor estimate "
            "picked another surface");
  }

  // Leveling about the origin, then the start pose in the field frame.
  t = Clock::now();
  const Eigen::Matrix3d level = levelingRotation(result.floor.normal);
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.linear() =
    Eigen::AngleAxisd(params.start_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() * level;
  transform.translation() = Eigen::Vector3d(params.start_x, params.start_y, 0.0);
  result.transform = transform;
  // R * n = +z and the planar part of the transform keeps z: the floor is
  // horizontal at z = offset.
  result.floor_z = result.floor.offset;

  const double crop_lo = result.floor_z + params.z_min;
  const double crop_hi = result.floor_z + params.z_max;
  std::vector<Eigen::Vector3f> moved;
  moved.reserve(points.size());
  for (const auto & p : points) {
    const Eigen::Vector3d q = transform * p.cast<double>();
    if (q.z() < crop_lo || q.z() > crop_hi) {
      continue;
    }
    moved.emplace_back(q.cast<float>());
  }
  result.counts.cropped = points.size() - moved.size();
  result.timings.transform_seconds = secondsSince(t);

  t = Clock::now();
  std::size_t removed = 0;
  result.points = removeRadiusOutliers(
    moved, params.outlier_radius, params.outlier_min_neighbors, &removed);
  result.counts.outliers = removed;
  result.counts.output = result.points.size();
  result.timings.filter_seconds = secondsSince(t);
  if (result.points.empty()) {
    throw std::runtime_error("no points are left after the z crop and the outlier filter");
  }
  result.timings.total_seconds = secondsSince(t_total);
  return result;
}

}  // namespace small_gicp_relocalization
