// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.
//
// On-site tool: turns the raw LIO map saved during a mapping run into the prior
// map and the global relocalization bundle in one go (see map_preparation.hpp):
//
//   DIR/prior.pcd            leveled, cleaned, aligned: the tracking target
//   DIR/bundle/              Scan Context bundle built from that cloud
//   DIR/prepare_report.yaml  transform, floor, counts, timings, all parameters
//
// Thin CLI / PCL wrapper around prepareMap() and generateBundleFromCloud().
// This file has a main() and therefore lives outside src/ (the package library
// globs src/*.cpp).

#include <chrono>
#include <cmath>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "bundle_cli.hpp"
#include "small_gicp_relocalization/bundle_builder.hpp"
#include "small_gicp_relocalization/map_bundle.hpp"
#include "small_gicp_relocalization/map_preparation.hpp"

namespace
{

namespace fs = std::filesystem;
using bundle_cli::ArgParser;
using bundle_cli::BundleOptions;
using bundle_cli::UsageError;
using small_gicp_relocalization::BundleBuildStats;
using small_gicp_relocalization::MapPreparationParams;
using small_gicp_relocalization::PreparedMap;

constexpr double kRadToDeg = 57.29577951308232;
constexpr const char * kPriorName = "prior.pcd";
constexpr const char * kBundleDirName = "bundle";
constexpr const char * kReportName = "prepare_report.yaml";

// Arena tuned bundle defaults (RMUL / RMUC), different from build_map_bundle.
BundleOptions arenaBundleDefaults()
{
  BundleOptions o;
  o.build.step = 0.5;
  o.build.clearance_radius = 0.3;
  o.build.scan_context.max_radius = 15.0;
  o.build.scan_context.num_rings = 30;
  return o;
}

void printUsage(std::ostream & os)
{
  const MapPreparationParams d;
  const BundleOptions bd = arenaBundleDefaults();
  os << "Usage: prepare_map --input raw.pcd --output DIR [options]\n"
     << "\n"
     << "Levels, cleans and aligns a raw LIO map (the frame of the LIO start pose) and builds\n"
     << "the global relocalization bundle. Writes DIR/prior.pcd, DIR/bundle/ and\n"
     << "DIR/prepare_report.yaml and prints the launch arguments to use.\n"
     << "\n"
     << "  --input FILE            raw map PCD saved by the LIO (required)\n"
     << "  --output DIR            new or empty output directory (required)\n"
     << "  --overwrite             allow a non-empty output directory\n"
     << "  --start-pose X Y YAW    where the mapping run started in the desired map frame\n"
     << "                          (metres, radians); the LIO origin is moved there so the PCD,\n"
     << "                          the nav grid map and the spawn priors share one frame\n"
     << "                          (default 0 0 0: keep the LIO start frame)\n"
     << "  --voxel M               voxel size of prior.pcd (default " << d.voxel << ")\n"
     << "  --outlier-radius M      radius outlier removal, 0 = off (default " << d.outlier_radius
     << ")\n"
     << "  --outlier-min-neighbors N  neighbours needed within the radius (default "
     << d.outlier_min_neighbors << ")\n"
     << "  --max-tilt-deg D        reject the map when the floor is tilted more (default "
     << d.max_tilt_rad * kRadToDeg << ")\n"
     << "  --z-min M --z-max M     crop relative to the floor after leveling (default " << d.z_min
     << " .. " << d.z_max << ")\n"
     << "\n"
     << "Bundle options (same as build_map_bundle; arena tuned defaults, ground z = floor):\n";
  bundle_cli::printBundleUsage(os, bd, "the fitted floor");
}

struct Options
{
  std::string input;
  std::string output;
  bool overwrite{false};
  bool help{false};
  MapPreparationParams prep;
  BundleOptions bundle{arenaBundleDefaults()};
};

Options parseArgs(int argc, char ** argv)
{
  Options o;
  ArgParser args(argc, argv, {}, {{"--start-pose", 3}});
  o.help = args.takeSwitch("--help") | args.takeSwitch("-h");
  o.overwrite = args.takeSwitch("--overwrite");
  if (auto v = args.take("--input")) {
    o.input = *v;
  }
  if (auto v = args.take("--output")) {
    o.output = *v;
  }
  if (auto v = args.takeMulti("--start-pose")) {
    if (v->size() != 3U) {
      throw UsageError("--start-pose needs X Y YAW");
    }
    o.prep.start_x = bundle_cli::toDouble("--start-pose", (*v)[0]);
    o.prep.start_y = bundle_cli::toDouble("--start-pose", (*v)[1]);
    o.prep.start_yaw = bundle_cli::toDouble("--start-pose", (*v)[2]);
  }
  args.number("--voxel", o.prep.voxel);
  args.number("--outlier-radius", o.prep.outlier_radius);
  args.integer("--outlier-min-neighbors", o.prep.outlier_min_neighbors);
  double max_tilt_deg = o.prep.max_tilt_rad * kRadToDeg;
  args.number("--max-tilt-deg", max_tilt_deg);
  o.prep.max_tilt_rad = max_tilt_deg / kRadToDeg;
  args.number("--z-min", o.prep.z_min);
  args.number("--z-max", o.prep.z_max);
  bundle_cli::parseBundleOptions(args, o.bundle);
  args.requireEmpty();
  if (!o.help && (o.input.empty() || o.output.empty())) {
    throw UsageError("--input and --output are required");
  }
  return o;
}

std::string launchArguments(const fs::path & prior, const fs::path & bundle)
{
  return "relocalization:=small_gicp prior_map:=" + prior.string() +
         " map_bundle:=" + bundle.string();
}

void writeReport(
  const fs::path & path, const Options & opt, const PreparedMap & prepared,
  const BundleBuildStats & stats, std::size_t bundle_map_points, std::size_t keyframes,
  int augment_count, double bundle_seconds, double total_seconds, const std::string & launch_args)
{
  std::ofstream out(path);
  if (!out) {
    throw std::runtime_error("cannot write " + path.string());
  }
  out << std::setprecision(10);
  const auto & t = prepared.transform;
  const Eigen::Vector3d rpy = small_gicp_relocalization::rollPitchYaw(t.rotation());
  const auto & p = opt.prep;
  const auto & b = opt.bundle.build;
  out << "# prepare_map report. transform: raw LIO map -> prior.pcd, p' = R * p + t.\n"
      << "version: 1\n"
      << "input: " << fs::absolute(opt.input).string() << "\n"
      << "output: " << fs::absolute(opt.output).string() << "\n"
      << "transform:\n"
      << "  xyz: [" << t.translation().x() << ", " << t.translation().y() << ", "
      << t.translation().z() << "]\n"
      << "  rpy_rad: [" << rpy.x() << ", " << rpy.y() << ", " << rpy.z() << "]\n"
      << "  rpy_deg: [" << rpy.x() * kRadToDeg << ", " << rpy.y() * kRadToDeg << ", "
      << rpy.z() * kRadToDeg << "]\n"
      << "  matrix: [";
  const Eigen::Matrix4d m = t.matrix();
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      out << m(r, c) << ((r == 3 && c == 3) ? "" : ", ");
    }
  }
  out << "]\n"
      << "floor:\n"
      << "  z: " << prepared.floor_z << "\n"
      << "  base_link_height: " << -prepared.floor_z << "\n"
      << "  tilt_corrected_deg: " << prepared.tilt_corrected_rad * kRadToDeg << "\n"
      << "  normal_raw: [" << prepared.floor.normal.x() << ", " << prepared.floor.normal.y()
      << ", " << prepared.floor.normal.z() << "]\n"
      << "  inliers: " << prepared.floor.inliers << "\n"
      << "  inlier_fraction: " << prepared.floor.inlier_fraction << "\n"
      << "  rms: " << prepared.floor.rms << "\n"
      << "counts:\n"
      << "  input: " << prepared.counts.input << "\n"
      << "  finite: " << prepared.counts.finite << "\n"
      << "  voxelized: " << prepared.counts.voxelized << "\n"
      << "  cropped: " << prepared.counts.cropped << "\n"
      << "  outliers_removed: " << prepared.counts.outliers << "\n"
      << "  prior_points: " << prepared.counts.output << "\n"
      << "  bundle_map_points: " << bundle_map_points << "\n"
      << "bundle:\n"
      << "  ground_z: " << stats.ground_z << "\n"
      << "  ground_z_source: " << (opt.bundle.build.ground_z ? "user" : "floor_fit")
      << "\n"
      << "  keyframes: " << keyframes << "\n"
      << "  augment_count: " << augment_count << "\n"
      << "  grid_positions: " << stats.grid_positions << "\n"
      << "  bounds_x: [" << stats.bounds_min.x() << ", " << stats.bounds_max.x() << "]\n"
      << "  bounds_y: [" << stats.bounds_min.y() << ", " << stats.bounds_max.y() << "]\n"
      << "timings_s:\n"
      << "  floor_estimation: " << prepared.timings.floor_seconds << "\n"
      << "  transform_crop: " << prepared.timings.transform_seconds << "\n"
      << "  outlier_removal: " << prepared.timings.filter_seconds << "\n"
      << "  preparation: " << prepared.timings.total_seconds << "\n"
      << "  bundle: " << bundle_seconds << "\n"
      << "  total: " << total_seconds << "\n"
      << "params:\n"
      << "  start_pose: [" << p.start_x << ", " << p.start_y << ", " << p.start_yaw << "]\n"
      << "  voxel: " << p.voxel << "\n"
      << "  outlier_radius: " << p.outlier_radius << "\n"
      << "  outlier_min_neighbors: " << p.outlier_min_neighbors << "\n"
      << "  max_tilt_deg: " << p.max_tilt_rad * kRadToDeg << "\n"
      << "  z_min: " << p.z_min << "\n"
      << "  z_max: " << p.z_max << "\n"
      << "  floor_inlier_threshold: " << p.floor.inlier_threshold << "\n"
      << "  floor_ransac_iterations: " << p.floor.ransac_iterations << "\n"
      << "  floor_seed: " << p.floor.seed << "\n"
      << "  map_voxel: " << opt.bundle.map_voxel << "\n"
      << "  step: " << b.step << "\n"
      << "  scan_voxel: " << b.scan_voxel << "\n"
      << "  sensor_height: " << b.sensor_height << "\n"
      << "  augment_offset: " << b.augment_offset << "\n"
      << "  clearance_radius: " << b.clearance_radius << "\n"
      << "  num_rings: " << b.scan_context.num_rings << "\n"
      << "  num_sectors: " << b.scan_context.num_sectors << "\n"
      << "  max_radius: " << b.scan_context.max_radius << "\n"
      << "  min_height: " << b.scan_context.min_height << "\n"
      << "  max_height: " << b.scan_context.max_height << "\n"
      << "  search_ratio: " << b.scan_context.search_ratio << "\n"
      << "  ring_blur: " << b.scan_context.ring_blur << "\n"
      << "launch_args: \"" << launch_args << "\"\n";
  if (!out) {
    throw std::runtime_error("cannot write " + path.string());
  }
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
    const auto elapsed = [&t_start]() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
      };
    // Refuse before any work: a non-empty directory may hold an earlier map.
    bundle_cli::checkOutputDirectory(opt.output, opt.overwrite);

    const std::vector<Eigen::Vector3f> raw = bundle_cli::loadPcdPoints(opt.input);
    const PreparedMap prepared = small_gicp_relocalization::prepareMap(raw, opt.prep);

    const fs::path out_dir = fs::absolute(fs::path(opt.output));
    fs::create_directories(out_dir);
    const fs::path prior_path = out_dir / kPriorName;
    bundle_cli::savePcdPoints(prior_path.string(), prepared.points);

    // The bundle is built from the prepared cloud, the floor of which is known
    // exactly: use the fitted floor as the ground unless the user gave one.
    BundleOptions bundle_opt = opt.bundle;
    if (!bundle_opt.build.ground_z) {
      bundle_opt.build.ground_z = prepared.floor_z;
    }
    const auto t_bundle = std::chrono::steady_clock::now();
    BundleBuildStats stats;
    std::size_t bundle_map_points = 0;
    const fs::path bundle_dir = out_dir / kBundleDirName;
    const auto bundle = bundle_cli::buildAndSaveBundle(
      prepared.points, bundle_opt, bundle_dir.string(), stats, bundle_map_points);
    const double bundle_seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t_bundle).count();

    const std::string launch_args = launchArguments(prior_path, bundle_dir);
    writeReport(
      out_dir / kReportName, opt, prepared, stats, bundle_map_points, stats.keyframes,
      bundle.augment_count, bundle_seconds, elapsed(), launch_args);

    const auto & t = prepared.transform;
    const Eigen::Vector3d rpy = small_gicp_relocalization::rollPitchYaw(t.rotation());
    std::cout << std::fixed << std::setprecision(3)
              << "prepare_map summary\n"
              << "  floor tilt corrected: " << prepared.tilt_corrected_rad * kRadToDeg
              << " deg (limit " << opt.prep.max_tilt_rad * kRadToDeg << ")\n"
              << "  floor:               z=" << prepared.floor_z << " m (base_link is "
              << -prepared.floor_z << " m above it), " << prepared.floor.inliers << " inliers ("
              << 100.0 * prepared.floor.inlier_fraction << " %), rms " << prepared.floor.rms
              << " m\n"
              << "  applied transform:   xyz [" << t.translation().x() << ", "
              << t.translation().y() << ", " << t.translation().z() << "] rpy [" << rpy.x()
              << ", " << rpy.y() << ", " << rpy.z() << "] rad\n"
              << "  points:              " << prepared.counts.input << " in -> "
              << prepared.counts.voxelized << " voxel -> -" << prepared.counts.cropped
              << " z crop -> -" << prepared.counts.outliers << " outliers -> "
              << prepared.counts.output << " (prior.pcd)\n"
              << "  bundle:              " << stats.keyframes << " keyframes x "
              << bundle.augment_count << " descriptors, map.pcd " << bundle_map_points
              << " points\n"
              << "  time:                floor " << prepared.timings.floor_seconds
              << " s, filter " << prepared.timings.transform_seconds + prepared.timings.filter_seconds
              << " s, bundle " << bundle_seconds << " s, total " << elapsed() << " s\n"
              << "  output:              " << out_dir.string() << "\n"
              << "  report:              " << (out_dir / kReportName).string() << "\n"
              << "\nLaunch the navigation with:\n  " << launch_args << "\n";
    if (std::abs(prepared.floor_z) > 0.3) {
      std::cout << "warning: the floor is " << std::abs(prepared.floor_z)
                << " m from the LIO origin; the origin should be base_link at the start. Check the "
                   "LIO base frame extrinsic, and set map_ground_z (default 0) to the base_link "
                   "height in this map.\n";
    }
    if (stats.keyframes < 50) {
      std::cout << "warning: only " << stats.keyframes
                << " keyframes; check that the run covered the arena (see the report).\n";
    }
  } catch (const std::exception & e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
