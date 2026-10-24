// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include "small_gicp_relocalization/self_map.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

#include "small_gicp_relocalization/global_reloc.hpp"

namespace small_gicp_relocalization
{

namespace
{

constexpr std::int64_t kKeyOffset = std::int64_t{1} << 20;
constexpr std::int64_t kKeyLimit = std::int64_t{1} << 21;

void requirePositive(double value, const char * name)
{
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument(std::string("self_map.") + name + " must be finite and > 0");
  }
}

// Packs the three voxel coordinates into 21 bits each. Returns false for
// coordinates outside +-2^20 voxels (a point that far is not a real scan point).
bool voxelKey(const Eigen::Vector3f & p, double inv_voxel, std::uint64_t & key)
{
  const double fx = std::floor(static_cast<double>(p.x()) * inv_voxel);
  const double fy = std::floor(static_cast<double>(p.y()) * inv_voxel);
  const double fz = std::floor(static_cast<double>(p.z()) * inv_voxel);
  const double limit = static_cast<double>(kKeyOffset);
  if (!(std::abs(fx) < limit && std::abs(fy) < limit && std::abs(fz) < limit)) {
    return false;  // also NaN / inf
  }
  const std::int64_t ix = static_cast<std::int64_t>(fx) + kKeyOffset;
  const std::int64_t iy = static_cast<std::int64_t>(fy) + kKeyOffset;
  const std::int64_t iz = static_cast<std::int64_t>(fz) + kKeyOffset;
  key = (static_cast<std::uint64_t>(ix) << 42) | (static_cast<std::uint64_t>(iy) << 21) |
    static_cast<std::uint64_t>(iz);
  return true;
}

static_assert(kKeyLimit == 2 * kKeyOffset, "21 bit voxel coordinates");

}  // namespace

void validateSelfMapParams(const SelfMapParams & p)
{
  requirePositive(p.keyframe_distance_m, "keyframe_distance_m");
  requirePositive(p.keyframe_yaw_rad, "keyframe_yaw_rad");
  requirePositive(p.map_voxel_m, "map_voxel_m");
  requirePositive(p.query_voxel_m, "query_voxel_m");
  if (p.min_keyframe_points < 1) {
    throw std::invalid_argument("self_map.min_keyframe_points must be >= 1");
  }
  if (p.max_keyframes < 1) {
    throw std::invalid_argument("self_map.max_keyframes must be >= 1");
  }
  if (p.max_map_points < 1) {
    throw std::invalid_argument("self_map.max_map_points must be >= 1");
  }
  if (!std::isfinite(p.height_offset) || !std::isfinite(p.ground_z) ||
    !std::isfinite(p.sensor_height))
  {
    throw std::invalid_argument("self_map.height_offset / ground_z / sensor_height must be finite");
  }
  validateScanContextParams(p.scan_context);
}

SelfMapBuilder::SelfMapBuilder(const SelfMapParams & params)
: params_(params)
{
  validateSelfMapParams(params_);
}

bool SelfMapBuilder::addScan(
  const Pose2 & map_to_base, const std::vector<Eigen::Vector3f> & points_map, double base_z)
{
  ++stats_.scans_seen;
  if (!std::isfinite(map_to_base.x) || !std::isfinite(map_to_base.y) ||
    !std::isfinite(map_to_base.yaw) || !std::isfinite(base_z))
  {
    ++stats_.rejected_invalid;
    return false;
  }
  if (static_cast<int>(keyframes_.size()) >= params_.max_keyframes) {
    ++stats_.rejected_max_keyframes;
    return false;
  }
  if (!keyframes_.empty()) {
    const double distance =
      std::hypot(map_to_base.x - last_keyframe_pose_.x, map_to_base.y - last_keyframe_pose_.y);
    const double dyaw = std::abs(wrapAngle(map_to_base.yaw - last_keyframe_pose_.yaw));
    if (distance < params_.keyframe_distance_m && dyaw < params_.keyframe_yaw_rad) {
      ++stats_.rejected_not_keyframe;
      return false;
    }
  }

  // Bundle descriptors are yaw-0 map-frame scans (see scan_context.hpp), so the
  // query construction of the node is used with a zero heading.
  const Eigen::Isometry3d map_to_base_yaw0 =
    toIsometry(Pose2{map_to_base.x, map_to_base.y, 0.0}, base_z);
  const std::vector<Eigen::Vector3f> query = buildQueryPoints(
    points_map, map_to_base_yaw0, params_.scan_context.max_radius, params_.query_voxel_m,
    params_.height_offset);
  if (static_cast<int>(query.size()) < params_.min_keyframe_points) {
    ++stats_.rejected_few_points;
    return false;
  }

  Keyframe keyframe;
  keyframe.id = static_cast<int>(keyframes_.size());
  keyframe.xy = Eigen::Vector2d(map_to_base.x, map_to_base.y);
  keyframe.descriptors.push_back(makeScanContext(query, params_.scan_context));

  // Group the scan per voxel first (insertion order), then merge the groups.
  const double inv_voxel = 1.0 / params_.map_voxel_m;
  scratch_.clear();
  for (const Eigen::Vector3f & p : points_map) {
    std::uint64_t key = 0;
    if (!voxelKey(p, inv_voxel, key)) {
      continue;
    }
    const auto it = scratch_.index.find(key);
    std::uint32_t slot = 0;
    if (it == scratch_.index.end()) {
      slot = static_cast<std::uint32_t>(scratch_.voxels.size());
      scratch_.index.emplace(key, slot);
      scratch_.voxels.push_back(Voxel{key, 0.0, 0.0, 0.0, 0U});
    } else {
      slot = it->second;
    }
    Voxel & v = scratch_.voxels[slot];
    v.sx += static_cast<double>(p.x());
    v.sy += static_cast<double>(p.y());
    v.sz += static_cast<double>(p.z());
    ++v.count;
  }
  const std::size_t max_points = static_cast<std::size_t>(params_.max_map_points);
  for (const Voxel & v : scratch_.voxels) {
    const auto it = map_.index.find(v.key);
    if (it != map_.index.end()) {
      Voxel & target = map_.voxels[it->second];
      if (target.count <= std::numeric_limits<std::uint32_t>::max() - v.count) {
        target.sx += v.sx;
        target.sy += v.sy;
        target.sz += v.sz;
        target.count += v.count;
      }
    } else if (map_.voxels.size() >= max_points) {
      ++stats_.dropped_voxels;
    } else {
      map_.index.emplace(v.key, static_cast<std::uint32_t>(map_.voxels.size()));
      map_.voxels.push_back(v);
    }
  }

  keyframes_.push_back(std::move(keyframe));
  last_keyframe_pose_ = map_to_base;
  ++stats_.keyframes_added;
  ++version_;
  cached_.reset();
  return true;
}

std::shared_ptr<const SelfMapSnapshot> SelfMapBuilder::snapshot()
{
  if (cached_) {
    return cached_;
  }
  auto snap = std::make_shared<SelfMapSnapshot>();
  snap->bundle.params = params_.scan_context;
  snap->bundle.ground_z = params_.ground_z;
  snap->bundle.sensor_height = params_.sensor_height;
  snap->bundle.augment_count = 1;
  snap->bundle.augment_offset = 0.0;
  snap->bundle.keyframes = keyframes_;
  snap->map_points.reserve(map_.voxels.size());
  for (const Voxel & v : map_.voxels) {
    const double inv = 1.0 / static_cast<double>(v.count);
    snap->map_points.emplace_back(
      static_cast<float>(v.sx * inv), static_cast<float>(v.sy * inv),
      static_cast<float>(v.sz * inv));
  }
  snap->version = version_;
  snap->keyframe_count = keyframes_.size();
  snap->dropped_voxels = stats_.dropped_voxels;
  cached_ = snap;
  return cached_;
}

void SelfMapBuilder::reset()
{
  if (keyframes_.empty()) {
    stats_ = SelfMapStats{};
    return;  // nothing changed: version and cached snapshot stay
  }
  ++version_;
  keyframes_.clear();
  map_.clear();
  scratch_.clear();
  stats_ = SelfMapStats{};
  last_keyframe_pose_ = Pose2{};
  cached_.reset();
}

}  // namespace small_gicp_relocalization
