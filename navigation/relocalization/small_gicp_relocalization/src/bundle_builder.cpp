// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include "small_gicp_relocalization/bundle_builder.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <tuple>

namespace small_gicp_relocalization
{

namespace
{

constexpr double kTwoPi = 6.28318530717958647692;

using VoxelKey = std::tuple<std::int64_t, std::int64_t, std::int64_t>;

VoxelKey voxelKey(const Eigen::Vector3f & p, double voxel)
{
  return VoxelKey{
    static_cast<std::int64_t>(std::floor(p.x() / voxel)),
    static_cast<std::int64_t>(std::floor(p.y() / voxel)),
    static_cast<std::int64_t>(std::floor(p.z() / voxel))};
}

bool finitePoint(const Eigen::Vector3f & p)
{
  return std::isfinite(p.x()) && std::isfinite(p.y()) && std::isfinite(p.z());
}

void requireFinitePositive(double value, const char * name)
{
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument(std::string(name) + " must be positive and finite");
  }
}

}  // namespace

std::vector<Eigen::Vector3f> voxelDownsampleCentroid(
  const std::vector<Eigen::Vector3f> & points, double voxel)
{
  if (!(voxel > 0.0)) {
    return points;
  }
  struct Acc
  {
    Eigen::Vector3d sum{Eigen::Vector3d::Zero()};
    std::size_t count{0};
  };
  std::map<VoxelKey, Acc> cells;
  for (const auto & p : points) {
    if (!finitePoint(p)) {
      continue;
    }
    Acc & a = cells[voxelKey(p, voxel)];
    a.sum += p.cast<double>();
    ++a.count;
  }
  std::vector<Eigen::Vector3f> out;
  out.reserve(cells.size());
  for (const auto & kv : cells) {
    out.push_back((kv.second.sum / static_cast<double>(kv.second.count)).cast<float>());
  }
  return out;
}

std::vector<Eigen::Vector3f> voxelDownsampleTop(
  const std::vector<Eigen::Vector3f> & points, double voxel)
{
  if (!(voxel > 0.0)) {
    return points;
  }
  std::map<VoxelKey, Eigen::Vector3f> cells;
  for (const auto & p : points) {
    if (!finitePoint(p)) {
      continue;
    }
    auto it = cells.find(voxelKey(p, voxel));
    if (it == cells.end()) {
      cells.emplace(voxelKey(p, voxel), p);
    } else if (p.z() > it->second.z()) {
      it->second = p;
    }
  }
  std::vector<Eigen::Vector3f> out;
  out.reserve(cells.size());
  for (const auto & kv : cells) {
    out.push_back(kv.second);
  }
  return out;
}

double estimateGroundZ(const std::vector<Eigen::Vector3f> & points, double bin, double window)
{
  requireFinitePositive(bin, "bin");
  requireFinitePositive(window, "window");
  std::vector<float> zs;
  zs.reserve(points.size());
  for (const auto & p : points) {
    if (finitePoint(p)) {
      zs.push_back(p.z());
    }
  }
  if (zs.empty()) {
    throw std::invalid_argument("cannot estimate ground height of an empty cloud");
  }
  std::sort(zs.begin(), zs.end());
  const double low = zs[zs.size() / 100];
  const int bins = std::max(1, static_cast<int>(std::ceil(window / bin)));
  std::vector<int> hist(static_cast<std::size_t>(bins), 0);
  for (const float z : zs) {
    const double rel = z - low;
    if (rel < 0.0 || rel >= window) {
      continue;
    }
    ++hist[std::min(static_cast<std::size_t>(rel / bin), hist.size() - 1U)];
  }
  int best_bin = 0;
  int best_count = -1;
  for (int i = 0; i < bins; ++i) {
    int smoothed = hist[static_cast<std::size_t>(i)];
    if (i > 0) {
      smoothed += hist[static_cast<std::size_t>(i - 1)];
    }
    if (i + 1 < bins) {
      smoothed += hist[static_cast<std::size_t>(i + 1)];
    }
    if (smoothed > best_count) {
      best_count = smoothed;
      best_bin = i;
    }
  }
  const double peak = low + (best_bin + 0.5) * bin;
  std::vector<float> near;
  for (const float z : zs) {
    if (std::abs(z - peak) <= 0.1) {
      near.push_back(z);
    }
  }
  if (near.empty()) {
    return peak;
  }
  return near[near.size() / 2];  // zs is sorted, so near is sorted
}

ScanCloud::ScanCloud(std::vector<Eigen::Vector3f> points, double cell_size)
: points_(std::move(points)), cell_size_(cell_size)
{
  requireFinitePositive(cell_size, "cell_size");
  points_.erase(
    std::remove_if(
      points_.begin(), points_.end(), [](const Eigen::Vector3f & p) {return !finitePoint(p);}),
    points_.end());
  if (points_.empty()) {
    return;
  }
  double max_x = -std::numeric_limits<double>::infinity();
  double max_y = max_x;
  min_x_ = std::numeric_limits<double>::infinity();
  min_y_ = min_x_;
  for (const auto & p : points_) {
    min_x_ = std::min<double>(min_x_, p.x());
    min_y_ = std::min<double>(min_y_, p.y());
    max_x = std::max<double>(max_x, p.x());
    max_y = std::max<double>(max_y, p.y());
  }
  const double nx = std::floor((max_x - min_x_) / cell_size_) + 1.0;
  const double ny = std::floor((max_y - min_y_) / cell_size_) + 1.0;
  if (nx * ny > 5.0e7) {
    throw std::invalid_argument("ScanCloud grid too large; increase cell_size");
  }
  nx_ = static_cast<int>(nx);
  ny_ = static_cast<int>(ny);
  const auto cell_of = [this](const Eigen::Vector3f & p) {
      const int cx = static_cast<int>((p.x() - min_x_) / cell_size_);
      const int cy = static_cast<int>((p.y() - min_y_) / cell_size_);
      return std::min(cy, ny_ - 1) * nx_ + std::min(cx, nx_ - 1);
    };
  cell_start_.assign(static_cast<std::size_t>(nx_) * ny_ + 1U, 0);
  for (const auto & p : points_) {
    ++cell_start_[static_cast<std::size_t>(cell_of(p)) + 1U];
  }
  for (std::size_t i = 1; i < cell_start_.size(); ++i) {
    cell_start_[i] += cell_start_[i - 1];
  }
  std::vector<int> fill(cell_start_.begin(), cell_start_.end() - 1);
  cell_points_.resize(points_.size());
  for (std::size_t i = 0; i < points_.size(); ++i) {
    cell_points_[static_cast<std::size_t>(fill[static_cast<std::size_t>(cell_of(points_[i]))]++)] =
      static_cast<int>(i);
  }
}

void ScanCloud::collectInRadius(
  const Eigen::Vector2d & center, double radius, std::vector<int> & out) const
{
  if (points_.empty()) {
    return;
  }
  const int x0 = std::max(0, static_cast<int>(std::floor((center.x() - radius - min_x_) / cell_size_)));
  const int x1 = std::min(nx_ - 1, static_cast<int>(std::floor((center.x() + radius - min_x_) / cell_size_)));
  const int y0 = std::max(0, static_cast<int>(std::floor((center.y() - radius - min_y_) / cell_size_)));
  const int y1 = std::min(ny_ - 1, static_cast<int>(std::floor((center.y() + radius - min_y_) / cell_size_)));
  const double r2 = radius * radius;
  for (int cy = y0; cy <= y1; ++cy) {
    for (int cx = x0; cx <= x1; ++cx) {
      const std::size_t cell = static_cast<std::size_t>(cy) * nx_ + cx;
      for (int k = cell_start_[cell]; k < cell_start_[cell + 1U]; ++k) {
        const int idx = cell_points_[static_cast<std::size_t>(k)];
        const Eigen::Vector3f & p = points_[static_cast<std::size_t>(idx)];
        const double dx = p.x() - center.x();
        const double dy = p.y() - center.y();
        if (dx * dx + dy * dy <= r2) {
          out.push_back(idx);
        }
      }
    }
  }
}

std::size_t ScanCloud::countInRadius(
  const Eigen::Vector2d & center, double radius, double z_min, double z_max) const
{
  std::vector<int> idx;
  collectInRadius(center, radius, idx);
  std::size_t n = 0;
  for (const int i : idx) {
    const float z = points_[static_cast<std::size_t>(i)].z();
    if (z >= z_min && z <= z_max) {
      ++n;
    }
  }
  return n;
}

std::vector<Eigen::Vector3f> generateVirtualScan(
  const ScanCloud & cloud, const Eigen::Vector2d & position, const VirtualScanParams & params)
{
  validateScanContextParams(params.scan_context);
  if (params.azimuth_bins < 1) {
    throw std::invalid_argument("azimuth_bins must be >= 1");
  }
  const double max_radius = params.scan_context.max_radius;
  const double min_height = params.scan_context.min_height;
  const double bin_scale = static_cast<double>(params.azimuth_bins) / kTwoPi;

  struct Item
  {
    int bin;
    float range;
    float tangent;
    int index;
    bool own;  // the point lies in this bin (otherwise it only occludes here)
  };
  if (!(params.occluder_half_width >= 0.0) || !(params.range_margin >= 0.0) ||
    !(params.range_margin_ratio >= 0.0) || params.range_margin_ratio >= 1.0)
  {
    throw std::invalid_argument("invalid occlusion parameters");
  }
  std::vector<int> near;
  cloud.collectInRadius(position, max_radius, near);
  std::vector<Item> items;
  items.reserve(near.size() * 3U);
  for (const int idx : near) {
    const Eigen::Vector3f & p = cloud.points()[static_cast<std::size_t>(idx)];
    if (p.z() < min_height) {
      continue;
    }
    const double dx = p.x() - position.x();
    const double dy = p.y() - position.y();
    const double range = std::hypot(dx, dy);
    if (range < 1e-3 || range >= max_radius) {
      continue;
    }
    double theta = std::atan2(dy, dx);
    if (theta < 0.0) {
      theta += kTwoPi;
    }
    const float tangent = static_cast<float>((p.z() - params.sensor_height) / range);
    const int own_bin = std::min(static_cast<int>(theta * bin_scale), params.azimuth_bins - 1);
    const double alpha = std::atan2(params.occluder_half_width, range);
    long long lo = static_cast<long long>(std::floor((theta - alpha) * bin_scale));
    long long hi = static_cast<long long>(std::floor((theta + alpha) * bin_scale));
    lo = std::min<long long>(lo, own_bin);
    hi = std::max<long long>(hi, own_bin);
    if (hi - lo + 1 > params.azimuth_bins) {  // covers the whole circle
      lo = own_bin - params.azimuth_bins / 2;
      hi = lo + params.azimuth_bins - 1;
    }
    for (long long b = lo; b <= hi; ++b) {
      const int bin = static_cast<int>(((b % params.azimuth_bins) + params.azimuth_bins) %
        params.azimuth_bins);
      items.push_back(Item{bin, static_cast<float>(range), tangent, idx, bin == own_bin});
    }
  }
  std::sort(items.begin(), items.end(), [](const Item & a, const Item & b) {
      if (a.bin != b.bin) {
        return a.bin < b.bin;
      }
      if (a.range != b.range) {
        return a.range < b.range;
      }
      if (a.index != b.index) {
        return a.index < b.index;
      }
      return a.own && !b.own;
    });

  std::vector<Eigen::Vector3f> out;
  const float margin = static_cast<float>(params.range_margin);
  const float ratio = static_cast<float>(params.range_margin_ratio);
  std::size_t begin = 0;
  while (begin < items.size()) {
    std::size_t end = begin;
    while (end < items.size() && items[end].bin == items[begin].bin) {
      ++end;
    }
    std::size_t behind = begin;  // first item not yet counted as occluder
    float max_tangent = -std::numeric_limits<float>::infinity();
    for (std::size_t i = begin; i < end; ++i) {
      const float limit = items[i].range * (1.0F - ratio) - margin;
      while (behind < i && items[behind].range < limit) {
        max_tangent = std::max(max_tangent, items[behind].tangent);
        ++behind;
      }
      if (items[i].own && items[i].tangent >= max_tangent) {
        const Eigen::Vector3f & p = cloud.points()[static_cast<std::size_t>(items[i].index)];
        out.emplace_back(
          static_cast<float>(p.x() - position.x()), static_cast<float>(p.y() - position.y()),
          p.z());
      }
    }
    begin = end;
  }
  return out;
}

MapBundle generateBundleFromCloud(
  const std::vector<Eigen::Vector3f> & points, const BundleBuildParams & params,
  BundleBuildStats * stats)
{
  validateScanContextParams(params.scan_context);
  requireFinitePositive(params.step, "step");
  requireFinitePositive(params.clearance_radius, "clearance_radius");
  requireFinitePositive(params.ground_support_radius, "ground_support_radius");
  if (!std::isfinite(params.scan_voxel) || !std::isfinite(params.sensor_height) ||
    !std::isfinite(params.augment_offset) || params.augment_offset < 0.0)
  {
    throw std::invalid_argument("scan_voxel, sensor_height, augment_offset must be finite");
  }
  if (params.augment_count < 1 || params.augment_count > kMaxAugmentCount) {
    throw std::invalid_argument(
            "augment_count must be in [1, " + std::to_string(kMaxAugmentCount) + "]");
  }
  if (params.min_ground_points < 0 || params.azimuth_bins < 1) {
    throw std::invalid_argument("min_ground_points >= 0 and azimuth_bins >= 1 required");
  }

  std::vector<Eigen::Vector3f> clean;
  clean.reserve(points.size());
  for (const auto & p : points) {
    if (finitePoint(p)) {
      clean.push_back(p);
    }
  }
  if (clean.empty()) {
    throw std::invalid_argument("input cloud has no finite points");
  }

  BundleBuildStats local;
  local.input_points = clean.size();
  if (params.ground_z) {
    if (!std::isfinite(*params.ground_z)) {
      throw std::invalid_argument("ground_z must be finite");
    }
    local.ground_z = *params.ground_z;
  } else {
    local.ground_z = estimateGroundZ(clean);
    local.ground_z_estimated = true;
  }

  // Ground-relative clouds: fine (all points) for the free-space checks, scan
  // (highest point per voxel) for the virtual scans.
  const float ground = static_cast<float>(local.ground_z);
  for (auto & p : clean) {
    p.z() -= ground;
  }
  Eigen::Vector2d lo(std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity());
  Eigen::Vector2d hi = -lo;
  for (const auto & p : clean) {
    lo = lo.cwiseMin(Eigen::Vector2d(p.x(), p.y()));
    hi = hi.cwiseMax(Eigen::Vector2d(p.x(), p.y()));
  }
  local.bounds_min = lo;
  local.bounds_max = hi;
  const ScanCloud scan_cloud(voxelDownsampleTop(clean, params.scan_voxel), 4.0);
  local.scan_points = scan_cloud.points().size();
  const ScanCloud fine_cloud(std::move(clean), 2.0);

  const auto is_free = [&](const Eigen::Vector2d & xy, bool * no_ground, bool * obstacle) {
      const bool ground_ok = fine_cloud.countInRadius(
        xy, params.ground_support_radius, -params.ground_band, params.ground_band) >=
        static_cast<std::size_t>(params.min_ground_points);
      if (!ground_ok) {
        if (no_ground != nullptr) {
          *no_ground = true;
        }
        return false;
      }
      const bool clear = fine_cloud.countInRadius(
        xy, params.clearance_radius, params.obstacle_min_height, params.obstacle_max_height) == 0U;
      if (!clear && obstacle != nullptr) {
        *obstacle = true;
      }
      return clear;
    };

  // Candidate grid and free-space filter (sequential: cheap and defines ids).
  std::vector<Eigen::Vector2d> centres;
  for (double y = lo.y() + 0.5 * params.step; y <= hi.y(); y += params.step) {
    for (double x = lo.x() + 0.5 * params.step; x <= hi.x(); x += params.step) {
      ++local.grid_positions;
      bool no_ground = false;
      bool obstacle = false;
      if (is_free(Eigen::Vector2d(x, y), &no_ground, &obstacle)) {
        centres.emplace_back(x, y);
      } else if (no_ground) {
        ++local.rejected_no_ground;
      } else if (obstacle) {
        ++local.rejected_obstacle;
      }
    }
  }
  if (centres.empty()) {
    throw std::invalid_argument(
            "no free keyframe position found (check ground_z, clearance and the map)");
  }

  MapBundle bundle;
  bundle.params = params.scan_context;
  bundle.ground_z = local.ground_z;
  bundle.sensor_height = params.sensor_height;
  bundle.augment_count = params.augment_count;
  bundle.augment_offset = params.augment_offset;
  bundle.keyframes.resize(centres.size());

  VirtualScanParams scan_params;
  scan_params.scan_context = params.scan_context;
  scan_params.sensor_height = params.sensor_height;
  scan_params.azimuth_bins = params.azimuth_bins;
  scan_params.range_margin = params.range_margin;
  scan_params.range_margin_ratio = params.range_margin_ratio;
  scan_params.occluder_half_width = params.scan_voxel > 0.0 ? 0.5 * params.scan_voxel : 0.1;

  std::size_t fallbacks = 0;
  const auto t0 = std::chrono::steady_clock::now();
  const long long count = static_cast<long long>(centres.size());
#pragma omp parallel for schedule(dynamic) reduction(+:fallbacks)
  for (long long i = 0; i < count; ++i) {
    Keyframe & kf = bundle.keyframes[static_cast<std::size_t>(i)];
    kf.id = static_cast<int>(i);
    kf.xy = centres[static_cast<std::size_t>(i)];
    kf.descriptors.reserve(static_cast<std::size_t>(params.augment_count));
    for (int a = 0; a < params.augment_count; ++a) {
      const Eigen::Vector2d pos = kf.xy + augmentOffset(a, params.augment_offset);
      if (a > 0 && !is_free(pos, nullptr, nullptr)) {
        kf.descriptors.push_back(kf.descriptors.front());
        ++fallbacks;
        continue;
      }
      kf.descriptors.push_back(
        makeScanContext(generateVirtualScan(scan_cloud, pos, scan_params), params.scan_context));
    }
  }
  local.descriptor_seconds =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  local.augment_fallbacks = fallbacks;
  local.keyframes = centres.size();
  if (stats != nullptr) {
    *stats = local;
  }
  return bundle;
}

}  // namespace small_gicp_relocalization
