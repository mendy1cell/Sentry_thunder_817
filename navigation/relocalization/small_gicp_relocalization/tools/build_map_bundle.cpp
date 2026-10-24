// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.
//
// Offline tool: builds a Scan Context map bundle (see map_bundle.hpp) from a
// prior map PCD. Thin CLI / PCL wrapper around generateBundleFromCloud().
// The input map must already be gravity aligned (z up); leveling is out of
// scope. This file has a main() and therefore lives outside src/ (the package
// library globs src/*.cpp).

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <iostream>
#include <map>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "small_gicp_relocalization/bundle_builder.hpp"
#include "small_gicp_relocalization/map_bundle.hpp"

namespace
{

namespace fs = std::filesystem;
using small_gicp_relocalization::BundleBuildParams;
using small_gicp_relocalization::BundleBuildStats;

struct UsageError : std::runtime_error
{
  using std::runtime_error::runtime_error;
};

void printUsage(std::ostream & os)
{
  const BundleBuildParams d;
  os << "Usage: build_map_bundle --input map.pcd --output bundle_dir [options]\n"
     << "\n"
     << "Builds a Scan Context map bundle (bundle.yaml, keyframes.txt, descriptors.bin,\n"
     << "map.pcd) for global relocalization. The map must be gravity aligned (z up).\n"
     << "\n"
     << "  --input FILE            prior map PCD (required)\n"
     << "  --output DIR            new or empty output directory (required)\n"
     << "  --overwrite             allow a non-empty output directory\n"
     << "  --ground-z Z            ground height in the map (default: auto-estimate, printed)\n"
     << "  --step M                keyframe grid spacing (default " << d.step << ")\n"
     << "  --map-voxel M           voxel size of the saved map.pcd (default 0.15)\n"
     << "  --scan-voxel M          voxel size of the virtual scans (default " << d.scan_voxel
     << ")\n"
     << "  --sensor-height M       lidar height above ground for visibility (default "
     << d.sensor_height << ")\n"
     << "  --augment-offset M      lateral augmentation offset (default " << d.augment_offset << ")\n"
     << "  --augment-count N       descriptors per keyframe, 1.." << small_gicp_relocalization::kMaxAugmentCount
     << " (default " << d.augment_count << ")\n"
     << "  --clearance-radius M    keyframes need no obstacle within this radius (default "
     << d.clearance_radius << ")\n"
     << "  --num-rings N           (default " << d.scan_context.num_rings << ")\n"
     << "  --num-sectors N         (default " << d.scan_context.num_sectors << ")\n"
     << "  --max-radius M          (default " << d.scan_context.max_radius << ")\n"
     << "  --min-height M          (default " << d.scan_context.min_height << ")\n"
     << "  --max-height M          (default " << d.scan_context.max_height << ")\n"
     << "  --search-ratio R        (default " << d.scan_context.search_ratio << ")\n"
     << "  --ring-blur W           ring neighbour weight of the distance, 0..0.5 (default "
     << d.scan_context.ring_blur << ")\n";
}

double toDouble(const std::string & flag, const std::string & text)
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

int toInt(const std::string & flag, const std::string & text)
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

struct Options
{
  std::string input;
  std::string output;
  bool overwrite{false};
  bool help{false};
  double map_voxel{0.15};
  BundleBuildParams build;
};

Options parseArgs(int argc, char ** argv)
{
  Options o;
  std::map<std::string, std::string> values;
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      o.help = true;
      continue;
    }
    if (arg == "--overwrite") {
      o.overwrite = true;
      continue;
    }
    if (arg.rfind("--", 0) != 0) {
      throw UsageError("unexpected argument: " + arg);
    }
    std::string value;
    const auto eq = arg.find('=');
    if (eq != std::string::npos) {
      value = arg.substr(eq + 1);
      arg = arg.substr(0, eq);
    } else {
      if (i + 1 >= argc) {
        throw UsageError("missing value for " + arg);
      }
      value = argv[++i];
    }
    values[arg] = value;
  }
  auto take = [&values](const std::string & flag) -> std::optional<std::string> {
      const auto it = values.find(flag);
      if (it == values.end()) {
        return std::nullopt;
      }
      std::string v = it->second;
      values.erase(it);
      return v;
    };
  auto number = [&](const std::string & flag, double & target) {
      if (auto v = take(flag)) {
        target = toDouble(flag, *v);
      }
    };
  auto integer = [&](const std::string & flag, int & target) {
      if (auto v = take(flag)) {
        target = toInt(flag, *v);
      }
    };
  if (auto v = take("--input")) {
    o.input = *v;
  }
  if (auto v = take("--output")) {
    o.output = *v;
  }
  if (auto v = take("--ground-z")) {
    o.build.ground_z = toDouble("--ground-z", *v);
  }
  number("--step", o.build.step);
  number("--map-voxel", o.map_voxel);
  number("--scan-voxel", o.build.scan_voxel);
  number("--sensor-height", o.build.sensor_height);
  number("--augment-offset", o.build.augment_offset);
  integer("--augment-count", o.build.augment_count);
  number("--clearance-radius", o.build.clearance_radius);
  integer("--num-rings", o.build.scan_context.num_rings);
  integer("--num-sectors", o.build.scan_context.num_sectors);
  number("--max-radius", o.build.scan_context.max_radius);
  number("--min-height", o.build.scan_context.min_height);
  number("--max-height", o.build.scan_context.max_height);
  number("--search-ratio", o.build.scan_context.search_ratio);
  number("--ring-blur", o.build.scan_context.ring_blur);
  if (!values.empty()) {
    throw UsageError("unknown option: " + values.begin()->first);
  }
  if (!o.help && (o.input.empty() || o.output.empty())) {
    throw UsageError("--input and --output are required");
  }
  return o;
}

}  // namespace

int main(int argc, char ** argv)
{
  Options opt;
  try {
    opt = parseArgs(argc, argv);
  } catch (const UsageError & e) {
    std::cerr << "error: " << e.what() << "\n\n";
    printUsage(std::cerr);
    return 2;
  }
  if (opt.help) {
    printUsage(std::cout);
    return 0;
  }

  try {
    const auto t_start = std::chrono::steady_clock::now();
    const fs::path out_dir(opt.output);
    if (fs::exists(out_dir)) {
      if (!fs::is_directory(out_dir)) {
        throw std::runtime_error("output exists and is not a directory: " + opt.output);
      }
      if (!opt.overwrite && !fs::is_empty(out_dir)) {
        throw std::runtime_error(
                "output directory is not empty (use --overwrite): " + opt.output);
      }
    }

    pcl::PointCloud<pcl::PointXYZ> cloud;
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(opt.input, cloud) == -1) {
      throw std::runtime_error("cannot read PCD file: " + opt.input);
    }
    std::vector<Eigen::Vector3f> raw;
    raw.reserve(cloud.size());
    for (const auto & p : cloud) {
      raw.emplace_back(p.x, p.y, p.z);
    }
    const auto voxelized = small_gicp_relocalization::voxelDownsampleCentroid(raw, opt.map_voxel);
    if (voxelized.empty()) {
      throw std::runtime_error("input map has no finite points");
    }

    BundleBuildStats stats;
    auto bundle = small_gicp_relocalization::generateBundleFromCloud(voxelized, opt.build, &stats);

    fs::create_directories(out_dir);
    pcl::PointCloud<pcl::PointXYZ> map_out;
    map_out.reserve(voxelized.size());
    for (const auto & p : voxelized) {
      map_out.emplace_back(p.x(), p.y(), p.z());
    }
    map_out.width = static_cast<std::uint32_t>(map_out.size());
    map_out.height = 1;
    map_out.is_dense = true;
    const fs::path map_path = out_dir / small_gicp_relocalization::kMapPcdName;
    if (pcl::io::savePCDFileBinary(map_path.string(), map_out) != 0) {
      throw std::runtime_error("cannot write " + map_path.string());
    }
    bundle.map_pcd_path = map_path.string();
    small_gicp_relocalization::saveMapBundle(bundle, opt.output);

    const double total =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    std::cout << "build_map_bundle summary\n"
              << "  input points:        " << raw.size() << "\n"
              << "  map points (voxel " << opt.map_voxel << "): " << voxelized.size() << "\n"
              << "  scan points (voxel " << opt.build.scan_voxel << "): " << stats.scan_points << "\n"
              << "  ground_z:            " << stats.ground_z
              << (stats.ground_z_estimated ? " (auto-estimated)" : " (given)") << "\n"
              << "  bounds x:            [" << stats.bounds_min.x() << ", " << stats.bounds_max.x()
              << "]\n"
              << "  bounds y:            [" << stats.bounds_min.y() << ", " << stats.bounds_max.y()
              << "]\n"
              << "  grid positions:      " << stats.grid_positions << " (rejected: no ground "
              << stats.rejected_no_ground << ", obstacle " << stats.rejected_obstacle << ")\n"
              << "  keyframes:           " << stats.keyframes << "\n"
              << "  descriptors:         " << stats.keyframes * bundle.augment_count << " ("
              << bundle.augment_count << " per keyframe, " << stats.augment_fallbacks
              << " reused centre)\n"
              << "  descriptor time:     " << stats.descriptor_seconds << " s\n"
              << "  total time:          " << total << " s\n"
              << "  output:              " << opt.output << "\n";
    const double diagonal = (stats.bounds_max - stats.bounds_min).norm();
    if (opt.build.scan_context.max_radius > 1.5 * diagonal) {
      std::cout << "hint: max_radius (" << opt.build.scan_context.max_radius
                << " m) is much larger than the map (diagonal " << diagonal
                << " m); most rings are empty. Consider --max-radius " << std::ceil(diagonal)
                << " and a smaller --step for a small arena.\n";
    }
  } catch (const std::exception & e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
