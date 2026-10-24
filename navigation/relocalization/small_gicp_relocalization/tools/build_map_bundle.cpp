// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.
//
// Offline tool: builds a Scan Context map bundle (see map_bundle.hpp) from a
// prior map PCD. Thin CLI / PCL wrapper around generateBundleFromCloud().
// The input map must already be gravity aligned (z up) and leveled: use
// prepare_map to level / clean a raw LIO map and build the bundle in one go.
// The option parsing is shared with prepare_map (bundle_cli.hpp). This file
// has a main() and therefore lives outside src/ (the package library globs
// src/*.cpp).

#include <chrono>
#include <cmath>
#include <exception>
#include <iostream>
#include <string>
#include <vector>

#include "bundle_cli.hpp"
#include "small_gicp_relocalization/bundle_builder.hpp"
#include "small_gicp_relocalization/map_bundle.hpp"

namespace
{

using bundle_cli::ArgParser;
using bundle_cli::BundleOptions;
using bundle_cli::UsageError;
using small_gicp_relocalization::BundleBuildStats;

void printUsage(std::ostream & os)
{
  const BundleOptions d;
  os << "Usage: build_map_bundle --input map.pcd --output bundle_dir [options]\n"
     << "\n"
     << "Builds a Scan Context map bundle (bundle.yaml, keyframes.txt, descriptors.bin,\n"
     << "map.pcd) for global relocalization. The map must be gravity aligned (z up);\n"
     << "prepare_map levels and cleans a raw LIO map and builds the bundle in one go.\n"
     << "\n"
     << "  --input FILE            prior map PCD (required)\n"
     << "  --output DIR            new or empty output directory (required)\n"
     << "  --overwrite             allow a non-empty output directory\n";
  bundle_cli::printBundleUsage(os, d, "auto-estimate, printed");
}

struct Options
{
  std::string input;
  std::string output;
  bool overwrite{false};
  bool help{false};
  BundleOptions bundle;
};

Options parseArgs(int argc, char ** argv)
{
  Options o;
  ArgParser args(argc, argv);
  o.help = args.takeSwitch("--help") | args.takeSwitch("-h");
  o.overwrite = args.takeSwitch("--overwrite");
  if (auto v = args.take("--input")) {
    o.input = *v;
  }
  if (auto v = args.take("--output")) {
    o.output = *v;
  }
  bundle_cli::parseBundleOptions(args, o.bundle);
  args.requireEmpty();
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
    bundle_cli::checkOutputDirectory(opt.output, opt.overwrite);
    const std::vector<Eigen::Vector3f> raw = bundle_cli::loadPcdPoints(opt.input);

    BundleBuildStats stats;
    std::size_t voxelized = 0;
    const auto bundle =
      bundle_cli::buildAndSaveBundle(raw, opt.bundle, opt.output, stats, voxelized);
    const auto & build = opt.bundle.build;

    const double total =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    std::cout << "build_map_bundle summary\n"
              << "  input points:        " << raw.size() << "\n"
              << "  map points (voxel " << opt.bundle.map_voxel << "): " << voxelized << "\n"
              << "  scan points (voxel " << build.scan_voxel << "): " << stats.scan_points << "\n"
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
    if (build.scan_context.max_radius > 1.5 * diagonal) {
      std::cout << "hint: max_radius (" << build.scan_context.max_radius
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
