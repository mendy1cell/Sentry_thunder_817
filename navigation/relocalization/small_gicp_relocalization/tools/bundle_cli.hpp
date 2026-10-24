// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.
//
// Command line helpers shared by the build_map_bundle and prepare_map tools:
// argument parsing, the bundle options, PCD I/O and the output directory
// check. Header only (each tool is its own executable).

#ifndef SMALL_GICP_RELOCALIZATION__TOOLS__BUNDLE_CLI_HPP_
#define SMALL_GICP_RELOCALIZATION__TOOLS__BUNDLE_CLI_HPP_

#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <iostream>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "small_gicp_relocalization/bundle_builder.hpp"
#include "small_gicp_relocalization/map_bundle.hpp"

namespace bundle_cli
{

namespace fs = std::filesystem;

struct UsageError : std::runtime_error
{
  using std::runtime_error::runtime_error;
};

inline double toDouble(const std::string & flag, const std::string & text)
{
  try {
    std::size_t used = 0;
    const double v = std::stod(text, &used);
    if (used != text.size()) {
      throw std::invalid_argument("trailing characters");
    }
    return v;
  } catch (const std::exception &) {
    throw UsageError("invalid number for " + flag + ": '" + text + "'");
  }
}

inline int toInt(const std::string & flag, const std::string & text)
{
  try {
    std::size_t used = 0;
    const int v = std::stoi(text, &used);
    if (used != text.size()) {
      throw std::invalid_argument("trailing characters");
    }
    return v;
  } catch (const std::exception &) {
    throw UsageError("invalid integer for " + flag + ": '" + text + "'");
  }
}

// `--flag value`, `--flag=value`, switches without a value (--help / -h /
// --overwrite and the extra ones given), and flags with a fixed number of
// values (`--start-pose X Y YAW`). Options are read with take*(); whatever is
// left afterwards is an unknown option.
class ArgParser
{
public:
  ArgParser(
    int argc, char ** argv, const std::set<std::string> & extra_switches = {},
    const std::map<std::string, int> & multi_value = {})
  {
    const std::set<std::string> switches = [&extra_switches]() {
        std::set<std::string> s{"--help", "-h", "--overwrite"};
        s.insert(extra_switches.begin(), extra_switches.end());
        return s;
      }();
    for (int i = 1; i < argc; ++i) {
      std::string arg = argv[i];
      if (switches.count(arg) != 0) {
        switches_.insert(arg);
        continue;
      }
      if (arg.rfind("--", 0) != 0) {
        throw UsageError("unexpected argument: " + arg);
      }
      std::vector<std::string> vals;
      const auto eq = arg.find('=');
      const auto multi = multi_value.find(eq == std::string::npos ? arg : arg.substr(0, eq));
      if (eq != std::string::npos) {
        if (multi != multi_value.end() && multi->second != 1) {
          throw UsageError(arg.substr(0, eq) + " takes " + std::to_string(multi->second) +
                  " values (no '=' form)");
        }
        vals.push_back(arg.substr(eq + 1));
        arg = arg.substr(0, eq);
      } else {
        const int count = multi == multi_value.end() ? 1 : multi->second;
        for (int k = 0; k < count; ++k) {
          if (i + 1 >= argc) {
            throw UsageError("missing value for " + arg);
          }
          vals.emplace_back(argv[++i]);
        }
      }
      values_[arg] = vals;
    }
  }

  bool takeSwitch(const std::string & name)
  {
    return switches_.erase(name) != 0;
  }

  std::optional<std::string> take(const std::string & flag)
  {
    const auto it = values_.find(flag);
    if (it == values_.end()) {
      return std::nullopt;
    }
    std::string v = it->second.front();
    values_.erase(it);
    return v;
  }

  std::optional<std::vector<std::string>> takeMulti(const std::string & flag)
  {
    const auto it = values_.find(flag);
    if (it == values_.end()) {
      return std::nullopt;
    }
    auto v = it->second;
    values_.erase(it);
    return v;
  }

  void number(const std::string & flag, double & target)
  {
    if (auto v = take(flag)) {
      target = toDouble(flag, *v);
    }
  }

  void integer(const std::string & flag, int & target)
  {
    if (auto v = take(flag)) {
      target = toInt(flag, *v);
    }
  }

  // Throws UsageError if any option was not consumed.
  void requireEmpty() const
  {
    if (!values_.empty()) {
      throw UsageError("unknown option: " + values_.begin()->first);
    }
    if (!switches_.empty()) {
      throw UsageError("unknown option: " + *switches_.begin());
    }
  }

private:
  std::map<std::string, std::vector<std::string>> values_;
  std::set<std::string> switches_;
};

// Options of the Scan Context bundle (the same in both tools).
struct BundleOptions
{
  double map_voxel{0.15};
  small_gicp_relocalization::BundleBuildParams build;
};

// Reads the bundle options; the values already in `o` are the defaults.
inline void parseBundleOptions(ArgParser & args, BundleOptions & o)
{
  if (auto v = args.take("--ground-z")) {
    o.build.ground_z = toDouble("--ground-z", *v);
  }
  args.number("--step", o.build.step);
  args.number("--map-voxel", o.map_voxel);
  args.number("--scan-voxel", o.build.scan_voxel);
  args.number("--sensor-height", o.build.sensor_height);
  args.number("--augment-offset", o.build.augment_offset);
  args.integer("--augment-count", o.build.augment_count);
  args.number("--clearance-radius", o.build.clearance_radius);
  args.integer("--num-rings", o.build.scan_context.num_rings);
  args.integer("--num-sectors", o.build.scan_context.num_sectors);
  args.number("--max-radius", o.build.scan_context.max_radius);
  args.number("--min-height", o.build.scan_context.min_height);
  args.number("--max-height", o.build.scan_context.max_height);
  args.number("--search-ratio", o.build.scan_context.search_ratio);
  args.number("--ring-blur", o.build.scan_context.ring_blur);
}

// Usage text of the bundle options; the defaults printed are those of `d`.
// `ground_z_text` describes the --ground-z default.
inline void printBundleUsage(
  std::ostream & os, const BundleOptions & d, const std::string & ground_z_text)
{
  os << "  --ground-z Z            ground height in the map (default: " << ground_z_text << ")\n"
     << "  --step M                keyframe grid spacing (default " << d.build.step << ")\n"
     << "  --map-voxel M           voxel size of the saved map.pcd (default " << d.map_voxel << ")\n"
     << "  --scan-voxel M          voxel size of the virtual scans (default "
     << d.build.scan_voxel << ")\n"
     << "  --sensor-height M       lidar height above ground for visibility (default "
     << d.build.sensor_height << ")\n"
     << "  --augment-offset M      lateral augmentation offset (default " << d.build.augment_offset
     << ")\n"
     << "  --augment-count N       descriptors per keyframe, 1.."
     << small_gicp_relocalization::kMaxAugmentCount << " (default " << d.build.augment_count << ")\n"
     << "  --clearance-radius M    keyframes need no obstacle within this radius (default "
     << d.build.clearance_radius << ")\n"
     << "  --num-rings N           (default " << d.build.scan_context.num_rings << ")\n"
     << "  --num-sectors N         (default " << d.build.scan_context.num_sectors << ")\n"
     << "  --max-radius M          (default " << d.build.scan_context.max_radius << ")\n"
     << "  --min-height M          (default " << d.build.scan_context.min_height << ")\n"
     << "  --max-height M          (default " << d.build.scan_context.max_height << ")\n"
     << "  --search-ratio R        (default " << d.build.scan_context.search_ratio << ")\n"
     << "  --ring-blur W           ring neighbour weight of the distance, 0..0.5 (default "
     << d.build.scan_context.ring_blur << ")\n";
}

// Throws if `dir` exists as a file, or is a non-empty directory and
// `overwrite` is false.
inline void checkOutputDirectory(const std::string & dir, bool overwrite)
{
  const fs::path out_dir(dir);
  if (fs::exists(out_dir)) {
    if (!fs::is_directory(out_dir)) {
      throw std::runtime_error("output exists and is not a directory: " + dir);
    }
    if (!overwrite && !fs::is_empty(out_dir)) {
      throw std::runtime_error("output directory is not empty (use --overwrite): " + dir);
    }
  }
}

inline std::vector<Eigen::Vector3f> loadPcdPoints(const std::string & path)
{
  pcl::PointCloud<pcl::PointXYZ> cloud;
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(path, cloud) == -1) {
    throw std::runtime_error("cannot read PCD file: " + path);
  }
  std::vector<Eigen::Vector3f> points;
  points.reserve(cloud.size());
  for (const auto & p : cloud) {
    points.emplace_back(p.x, p.y, p.z);
  }
  return points;
}

inline void savePcdPoints(const std::string & path, const std::vector<Eigen::Vector3f> & points)
{
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.reserve(points.size());
  for (const auto & p : points) {
    cloud.emplace_back(p.x(), p.y(), p.z());
  }
  cloud.width = static_cast<std::uint32_t>(cloud.size());
  cloud.height = 1;
  cloud.is_dense = true;
  if (pcl::io::savePCDFileBinary(path, cloud) != 0) {
    throw std::runtime_error("cannot write " + path);
  }
}

// Voxelizes `points` to map.pcd inside `dir` (created), builds the bundle
// from the voxelized cloud and writes it. Returns the bundle; `stats` and
// `voxelized_count` are filled.
inline small_gicp_relocalization::MapBundle buildAndSaveBundle(
  const std::vector<Eigen::Vector3f> & points, const BundleOptions & opt, const std::string & dir,
  small_gicp_relocalization::BundleBuildStats & stats, std::size_t & voxelized_count)
{
  const auto voxelized = small_gicp_relocalization::voxelDownsampleCentroid(points, opt.map_voxel);
  voxelized_count = voxelized.size();
  if (voxelized.empty()) {
    throw std::runtime_error("input map has no finite points");
  }
  auto bundle = small_gicp_relocalization::generateBundleFromCloud(voxelized, opt.build, &stats);
  fs::create_directories(fs::path(dir));
  const fs::path map_path = fs::path(dir) / small_gicp_relocalization::kMapPcdName;
  savePcdPoints(map_path.string(), voxelized);
  bundle.map_pcd_path = map_path.string();
  small_gicp_relocalization::saveMapBundle(bundle, dir);
  return bundle;
}

}  // namespace bundle_cli

#endif  // SMALL_GICP_RELOCALIZATION__TOOLS__BUNDLE_CLI_HPP_
