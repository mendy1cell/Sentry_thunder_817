// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#ifndef SMALL_GICP_RELOCALIZATION__MAP_BUNDLE_HPP_
#define SMALL_GICP_RELOCALIZATION__MAP_BUNDLE_HPP_

#include <string>
#include <vector>

#include <Eigen/Core>

#include "small_gicp_relocalization/scan_context.hpp"

namespace small_gicp_relocalization
{

// On-disk map bundle for global relocalization (no PCL dependency here):
//
//   <dir>/bundle.yaml      flat "key: value" text, see saveMapBundle()
//   <dir>/keyframes.txt    one line per keyframe: "id x y z" (map frame; z is
//                          the ground height, written for humans, x y matter)
//   <dir>/descriptors.bin  little-endian binary: magic "SCDB", uint32 version,
//                          uint32 num_rings, num_sectors, keyframe_count,
//                          augment_count, then float32 data, keyframe-major,
//                          then augment index, each descriptor column-major
//                          (num_rings x num_sectors)
//   <dir>/map.pcd          the registration map (original coordinates)

constexpr int kMapBundleVersion = 1;
constexpr const char * kBundleYamlName = "bundle.yaml";
constexpr const char * kKeyframesName = "keyframes.txt";
constexpr const char * kDescriptorsName = "descriptors.bin";
constexpr const char * kMapPcdName = "map.pcd";
// Upper bound of augment_count (size of the offset pattern, see
// augmentOffset()).
constexpr int kMaxAugmentCount = 9;

struct Keyframe
{
  int id{0};
  // Map-frame position of the keyframe centre.
  Eigen::Vector2d xy{Eigen::Vector2d::Zero()};
  // Exactly augment_count descriptors; index 0 is the centre, the others are
  // virtual scans from augmentOffset(index, augment_offset) around it. All are
  // yaw-0 map-frame scans. An augmented descriptor that is bit-identical to
  // descriptors[0] stands for an offset position that was not free (inside an
  // obstacle / off the map); searches ignore it.
  std::vector<Descriptor> descriptors;
};

struct MapBundle
{
  ScanContextParams params;
  // Ground height in the map frame (descriptor space has the ground at 0).
  double ground_z{0.0};
  // Informational: lidar height above ground used for the virtual scans [m].
  double sensor_height{0.0};
  int augment_count{1};
  // Distance of the lateral augmentation offsets [m].
  double augment_offset{0.0};
  std::vector<Keyframe> keyframes;
  // Path of map.pcd. Set by loadMapBundle(); saveMapBundle() copies the file
  // into the bundle directory when it is set and not already there.
  std::string map_pcd_path;
};

// Map-frame offset of augmented descriptor `index` (0 = centre) for the given
// distance: centre, +x, -x, +y, -y, (+,+), (-,-), (+,-), (-,+) times
// `distance` (diagonals use the same x / y offset, not a normalised one).
Eigen::Vector2d augmentOffset(int index, double distance);

// Throws std::runtime_error with a descriptive message when the bundle is
// inconsistent (sizes, finite values, unique ids, augment_count range, ...).
void validateMapBundle(const MapBundle & bundle);

// Writes bundle.yaml, keyframes.txt, descriptors.bin into `dir` (created if
// needed, files overwritten). Validates first. Floating point values are
// written losslessly so a load gives back identical data. Throws
// std::runtime_error on invalid input or I/O errors.
void saveMapBundle(const MapBundle & bundle, const std::string & dir);

// Loads and strictly validates a bundle: version, required / unknown / duplicate
// keys, header vs yaml agreement, exact file sizes, finite and non-negative
// descriptor values, existing map.pcd. Throws std::runtime_error.
MapBundle loadMapBundle(const std::string & dir);

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__MAP_BUNDLE_HPP_
