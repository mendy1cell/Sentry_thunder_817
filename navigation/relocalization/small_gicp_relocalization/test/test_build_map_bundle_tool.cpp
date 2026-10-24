// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.
//
// Runs the built build_map_bundle executable on a small synthetic PCD and
// loads the resulting bundle back.

#include <unistd.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include <gtest/gtest.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "small_gicp_relocalization/map_bundle.hpp"

#ifndef BUILD_MAP_BUNDLE_EXE
#error "BUILD_MAP_BUNDLE_EXE must point at the build_map_bundle executable"
#endif

namespace small_gicp_relocalization
{
namespace
{

namespace fs = std::filesystem;

class TempDir
{
public:
  TempDir()
  {
    path_ = fs::temp_directory_path() / ("build_map_bundle_tool_test_" + std::to_string(::getpid()));
    fs::remove_all(path_);
    fs::create_directories(path_);
  }
  ~TempDir()
  {
    std::error_code ec;
    fs::remove_all(path_, ec);
  }
  TempDir(const TempDir &) = delete;
  TempDir & operator=(const TempDir &) = delete;
  const fs::path & path() const {return path_;}

private:
  fs::path path_;
};

// 10 x 8 m room, floor at z = -0.5, 2 m walls, one 1 m box.
pcl::PointCloud<pcl::PointXYZ> makeRoom()
{
  pcl::PointCloud<pcl::PointXYZ> cloud;
  const float ground = -0.5F;
  for (float x = 0.0F; x <= 10.0F; x += 0.1F) {
    for (float y = 0.0F; y <= 8.0F; y += 0.1F) {
      cloud.emplace_back(x, y, ground);
    }
  }
  for (float z = 0.1F; z <= 2.0F; z += 0.1F) {
    for (float t = 0.0F; t <= 10.0F; t += 0.1F) {
      cloud.emplace_back(t, 0.0F, ground + z);
      cloud.emplace_back(t, 8.0F, ground + z);
    }
    for (float t = 0.0F; t <= 8.0F; t += 0.1F) {
      cloud.emplace_back(0.0F, t, ground + z);
      cloud.emplace_back(10.0F, t, ground + z);
    }
    for (float t = 0.0F; t <= 1.0F; t += 0.1F) {
      cloud.emplace_back(6.0F + t, 3.0F, ground + z);
      cloud.emplace_back(6.0F + t, 4.0F, ground + z);
      cloud.emplace_back(6.0F, 3.0F + t, ground + z);
      cloud.emplace_back(7.0F, 3.0F + t, ground + z);
    }
  }
  cloud.width = static_cast<std::uint32_t>(cloud.size());
  cloud.height = 1;
  cloud.is_dense = true;
  return cloud;
}

int run(const std::string & args)
{
  const std::string command = std::string("\"") + BUILD_MAP_BUNDLE_EXE + "\" " + args;
  return std::system(command.c_str());
}

TEST(BuildMapBundleTool, GeneratesLoadableBundle)
{
  TempDir tmp;
  const fs::path input = tmp.path() / "room.pcd";
  const fs::path output = tmp.path() / "bundle";
  const fs::path log = tmp.path() / "log.txt";
  ASSERT_EQ(pcl::io::savePCDFileBinary(input.string(), makeRoom()), 0);

  const int status = run(
    "--input \"" + input.string() + "\" --output \"" + output.string() +
    "\" --step 1.5 --max-radius 15 > \"" + log.string() + "\" 2>&1");
  ASSERT_EQ(status, 0);

  std::ifstream in(log);
  std::stringstream text;
  text << in.rdbuf();
  EXPECT_NE(text.str().find("(auto-estimated)"), std::string::npos) << text.str();
  EXPECT_NE(text.str().find("keyframes:"), std::string::npos) << text.str();

  const MapBundle bundle = loadMapBundle(output.string());
  EXPECT_NEAR(bundle.ground_z, -0.5, 0.05);
  EXPECT_EQ(bundle.augment_count, 3);
  EXPECT_DOUBLE_EQ(bundle.params.max_radius, 15.0);
  EXPECT_GT(bundle.keyframes.size(), 10U);
  for (const auto & kf : bundle.keyframes) {
    EXPECT_GT(kf.xy.x(), 0.0);
    EXPECT_LT(kf.xy.x(), 10.0);
    EXPECT_GT(kf.xy.y(), 0.0);
    EXPECT_LT(kf.xy.y(), 8.0);
    // The box (6..7, 3..4) is an obstacle: no keyframe within the clearance.
    const bool near_box = kf.xy.x() > 5.6 && kf.xy.x() < 7.4 && kf.xy.y() > 2.6 && kf.xy.y() < 4.4;
    EXPECT_FALSE(near_box) << kf.xy.transpose();
    ASSERT_EQ(kf.descriptors.size(), 3U);
    EXPECT_GT(kf.descriptors[0].maxCoeff(), 0.0F);
  }
  ASSERT_TRUE(fs::exists(bundle.map_pcd_path));
  pcl::PointCloud<pcl::PointXYZ> map;
  ASSERT_EQ(pcl::io::loadPCDFile<pcl::PointXYZ>(bundle.map_pcd_path, map), 0);
  EXPECT_GT(map.size(), 1000U);
  // map.pcd keeps the original coordinates (floor at -0.5).
  float min_z = 1e9F;
  for (const auto & p : map) {
    min_z = std::min(min_z, p.z);
  }
  EXPECT_NEAR(min_z, -0.5F, 0.1F);
}

TEST(BuildMapBundleTool, ExplicitGroundAndOptionErrors)
{
  TempDir tmp;
  const fs::path input = tmp.path() / "room.pcd";
  ASSERT_EQ(pcl::io::savePCDFileBinary(input.string(), makeRoom()), 0);
  const std::string quiet = " > /dev/null 2>&1";

  const fs::path out = tmp.path() / "given";
  EXPECT_EQ(
    run("--input \"" + input.string() + "\" --output \"" + out.string() +
    "\" --ground-z -0.5 --augment-count 1 --step 2" + quiet), 0);
  const MapBundle bundle = loadMapBundle(out.string());
  EXPECT_DOUBLE_EQ(bundle.ground_z, -0.5);
  EXPECT_EQ(bundle.augment_count, 1);

  // Non-empty output directory is refused without --overwrite.
  EXPECT_NE(
    run("--input \"" + input.string() + "\" --output \"" + out.string() + "\"" + quiet), 0);
  EXPECT_EQ(
    run("--input \"" + input.string() + "\" --output \"" + out.string() +
    "\" --overwrite --augment-count 2" + quiet), 0);
  EXPECT_EQ(loadMapBundle(out.string()).augment_count, 2);

  // Usage errors and missing input.
  EXPECT_NE(run("--output \"" + (tmp.path() / "x").string() + "\"" + quiet), 0);
  EXPECT_NE(run("--input \"" + input.string() + "\" --output x --bogus 1" + quiet), 0);
  EXPECT_NE(
    run("--input \"" + (tmp.path() / "missing.pcd").string() + "\" --output \"" +
    (tmp.path() / "y").string() + "\"" + quiet), 0);
  EXPECT_EQ(run("--help" + quiet), 0);
}

}  // namespace
}  // namespace small_gicp_relocalization
