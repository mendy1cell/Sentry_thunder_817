// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#ifndef SMALL_GICP_RELOCALIZATION__SELF_MAP_HPP_
#define SMALL_GICP_RELOCALIZATION__SELF_MAP_HPP_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "small_gicp_relocalization/map_bundle.hpp"
#include "small_gicp_relocalization/pose2.hpp"
#include "small_gicp_relocalization/scan_context.hpp"

namespace small_gicp_relocalization
{

// "Self map" (Phase 3B): a map built on the fly from the robot's own scans,
// for a match that starts without any prior map. At the start the map frame is
// the LIO odom frame (identity map->odom); if the LIO later restarts or
// diverges, the node needs a map to find its place again. This builder keeps
// a voxel-merged point map (registration target) and a Scan Context keyframe
// bundle (global search) of everything the robot has seen, in the MAP frame.
//
// Pure code, no ROS. Not thread-safe: the owner serializes all calls.
//
// Frame contract: the builder only ever sees MAP-FRAME data (`points_map`, the
// robot pose in the map frame). It never stores odom-frame data, so a change
// of map->odom (LIO restart, relocalization jump) needs nothing inside: scans
// added afterwards are passed in the (new) map frame by the caller, older
// keyframes and map points keep the map-frame coordinates they were added
// with. This only stays consistent if the caller adds a scan when its
// map->base pose is trustworthy (tracking NORMAL); a scan registered with a
// wrong map->odom would put a second copy of the walls into the map.

struct SelfMapParams
{
  // A scan becomes a keyframe if it is the first one, or the robot moved at
  // least keyframe_distance_m or turned at least keyframe_yaw_rad since the
  // LAST KEYFRAME.
  double keyframe_distance_m{1.0};
  double keyframe_yaw_rad{0.52};  // 30 deg
  // A candidate keyframe whose query cloud (within scan_context.max_radius,
  // after the query_voxel_m reduction) has fewer points is rejected.
  int min_keyframe_points{300};
  // No keyframes are added beyond this (the map stops growing; a match lasts a
  // few minutes, so 600 keyframes at 1 m spacing is far more than needed).
  int max_keyframes{600};

  // Voxel size of the merged map; one centroid point per voxel [m].
  double map_voxel_m{0.15};
  // Upper bound of the merged map. When it is reached no new voxels are
  // created (existing voxels still refine their centroid) and the refused
  // voxels are counted in SelfMapStats::dropped_voxels.
  int max_map_points{200000};

  // Descriptor parameters; the same ones the global search of the bundle uses
  // (num_rings / num_sectors / max_radius / height band, search_ratio and
  // ring_blur are copied into MapBundle::params).
  ScanContextParams scan_context{30, 90, 15.0, 0.15, 3.0, 0.1, 0.25};
  // Highest-point voxel of the keyframe scan, like the node's query [m].
  double query_voxel_m{0.2};
  // Height of base_link above the floor (baseHeightAboveGround()); added to the
  // descriptor heights exactly as in buildQueryPoints().
  double height_offset{0.0};
  // Map z of the floor, written to MapBundle::ground_z.
  double ground_z{0.0};
  // Informational (MapBundle::sensor_height).
  double sensor_height{0.0};
};

// Throws std::invalid_argument when a parameter is unusable.
void validateSelfMapParams(const SelfMapParams & params);

struct SelfMapStats
{
  std::uint64_t scans_seen{0};
  std::uint64_t keyframes_added{0};
  // Not far enough from the last keyframe.
  std::uint64_t rejected_not_keyframe{0};
  // Keyframe candidate with too few query points.
  std::uint64_t rejected_few_points{0};
  // max_keyframes reached.
  std::uint64_t rejected_max_keyframes{0};
  // Non-finite pose / base_z.
  std::uint64_t rejected_invalid{0};
  // Voxel creations refused because max_map_points was reached (a voxel that
  // is refused again by a later keyframe counts again).
  std::uint64_t dropped_voxels{0};
};

// Immutable copy of the builder state; safe to hand to another thread.
struct SelfMapSnapshot
{
  // Keyframes in the map frame, one real (non augmented) descriptor each:
  // augment_count 1, augment_offset 0, map_pcd_path empty. The descriptor is
  // the yaw-0 map-frame scan from the keyframe position, the bundle convention
  // (see scan_context.hpp), so searchCandidates() returns map-frame yaw seeds.
  // With no keyframe yet the bundle is empty and does NOT pass
  // validateMapBundle() (it requires keyframes).
  MapBundle bundle;
  // Voxel centroids in the map frame (registration target).
  std::vector<Eigen::Vector3f> map_points;
  // Increases with every change of the builder; 0 = never changed.
  std::uint64_t version{0};
  std::size_t keyframe_count{0};
  std::uint64_t dropped_voxels{0};
};

class SelfMapBuilder
{
public:
  // Throws std::invalid_argument (see validateSelfMapParams()).
  explicit SelfMapBuilder(const SelfMapParams & params);

  // Offers one registered scan.
  // - `points_map`: the scan in the MAP frame (world points, z in the map
  //   frame; non-finite points are skipped).
  // - `map_to_base`: robot position / heading in the map frame.
  // - `base_z`: map z of base_link.
  // Returns true when the scan became a keyframe (its points are merged, its
  // descriptor stored, version bumped); false when it was not added (see
  // SelfMapStats). The descriptor is built like the node's query (heights
  // z - base_z + height_offset, see buildQueryPoints()) but with yaw 0, because
  // bundle descriptors are yaw-0 map-frame scans.
  bool addScan(
    const Pose2 & map_to_base, const std::vector<Eigen::Vector3f> & points_map, double base_z);

  // Immutable snapshot of the current state. The same pointer is returned until
  // addScan() adds a keyframe or reset() clears a non-empty builder, so it is
  // cheap to poll. Building a new one copies the descriptors and the map
  // points (a few ms for 600 keyframes / 200k points).
  std::shared_ptr<const SelfMapSnapshot> snapshot();

  // Drops all keyframes and points and clears the stats; ids restart at 0. The
  // version still increases (never goes back) when something was dropped; an
  // empty builder is left as it is.
  void reset();

  std::size_t keyframeCount() const {return keyframes_.size();}
  std::size_t pointCount() const {return map_.voxels.size();}
  std::uint64_t version() const {return version_;}
  const SelfMapStats & stats() const {return stats_;}
  const SelfMapParams & params() const {return params_;}

private:
  struct Voxel
  {
    std::uint64_t key{0};
    double sx{0.0};
    double sy{0.0};
    double sz{0.0};
    std::uint32_t count{0};
  };

  // Voxels in insertion order (deterministic output) plus a key index.
  struct VoxelStore
  {
    std::vector<Voxel> voxels;
    std::unordered_map<std::uint64_t, std::uint32_t> index;
    void clear()
    {
      voxels.clear();
      index.clear();
    }
  };

  SelfMapParams params_;
  std::vector<Keyframe> keyframes_;
  Pose2 last_keyframe_pose_;
  VoxelStore map_;
  // Per-scan accumulation, reused between calls.
  VoxelStore scratch_;
  SelfMapStats stats_;
  std::uint64_t version_{0};
  std::shared_ptr<const SelfMapSnapshot> cached_;
};

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__SELF_MAP_HPP_
