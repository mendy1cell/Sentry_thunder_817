// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.
//
// Runs the built prepare_map executable (and the onsite_map script with a fake
// ros2) on a synthetic tilted PCD and checks the outputs.

#include <unistd.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "small_gicp_relocalization/map_bundle.hpp"
#include "small_gicp_relocalization/map_preparation.hpp"

#ifndef PREPARE_MAP_EXE
#error "PREPARE_MAP_EXE must point at the prepare_map executable"
#endif
#ifndef ONSITE_MAP_SCRIPT
#error "ONSITE_MAP_SCRIPT must point at tools/onsite_map.sh"
#endif

namespace small_gicp_relocalization
{
namespace
{

namespace fs = std::filesystem;

constexpr double kDeg = 0.017453292519943295;

class TempDir
{
public:
  TempDir()
  {
    path_ = fs::temp_directory_path() / ("prepare_map_tool_test_" + std::to_string(::getpid()));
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

// 12 x 8 m room around the origin, floor at z = -0.06, 1.5 m walls, one box,
// seen from a LIO frame that is tilted by `roll` / `pitch` degrees.
pcl::PointCloud<pcl::PointXYZ> makeTiltedRoom(double roll_deg, double pitch_deg)
{
  std::mt19937 rng(7U);
  std::normal_distribution<double> noise(0.0, 0.005);
  const double floor_z = -0.06;
  const Eigen::Matrix3d q = (Eigen::AngleAxisd(pitch_deg * kDeg, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll_deg * kDeg, Eigen::Vector3d::UnitX())).toRotationMatrix();
  pcl::PointCloud<pcl::PointXYZ> cloud;
  const auto add = [&](double x, double y, double z) {
      const Eigen::Vector3d p = q.transpose() *
        Eigen::Vector3d(x + noise(rng), y + noise(rng), z + noise(rng));
      cloud.emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()));
    };
  for (double x = -6.0; x <= 6.0; x += 0.05) {
    for (double y = -4.0; y <= 4.0; y += 0.05) {
      add(x, y, floor_z);
    }
  }
  for (double z = floor_z + 0.05; z <= floor_z + 1.5; z += 0.05) {
    for (double t = -6.0; t <= 6.0; t += 0.05) {
      add(t, -4.0, z);
      add(t, 4.0, z);
    }
    for (double t = -4.0; t <= 4.0; t += 0.05) {
      add(-6.0, t, z);
      add(6.0, t, z);
    }
  }
  for (double u = 0.0; u <= 1.0; u += 0.05) {
    for (double z = floor_z + 0.05; z <= floor_z + 0.8; z += 0.05) {
      add(2.0 + u, 1.0, z);
      add(2.0 + u, 2.0, z);
      add(2.0, 1.0 + u, z);
      add(3.0, 1.0 + u, z);
    }
  }
  cloud.width = static_cast<std::uint32_t>(cloud.size());
  cloud.height = 1;
  cloud.is_dense = true;
  return cloud;
}

std::vector<Eigen::Vector3f> toPoints(const pcl::PointCloud<pcl::PointXYZ> & cloud)
{
  std::vector<Eigen::Vector3f> points;
  for (const auto & p : cloud) {
    points.emplace_back(p.x, p.y, p.z);
  }
  return points;
}

int run(const std::string & args)
{
  const std::string command = std::string("\"") + PREPARE_MAP_EXE + "\" " + args;
  return std::system(command.c_str());
}

std::string slurp(const fs::path & path)
{
  std::ifstream in(path);
  std::stringstream text;
  text << in.rdbuf();
  return text.str();
}

// "section.key" -> raw value text of the report (two levels, `key: value`).
std::map<std::string, std::string> parseReport(const std::string & text)
{
  std::map<std::string, std::string> out;
  std::istringstream in(text);
  std::string line;
  std::string section;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    const auto colon = line.find(':');
    if (colon == std::string::npos) {
      continue;
    }
    const bool nested = line[0] == ' ';
    std::string key = line.substr(nested ? 2 : 0, colon - (nested ? 2 : 0));
    std::string value = line.substr(colon + 1);
    const auto first = value.find_first_not_of(' ');
    value = first == std::string::npos ? "" : value.substr(first);
    if (!nested && value.empty()) {
      section = key;
      continue;
    }
    out[nested ? section + "." + key : key] = value;
  }
  return out;
}

std::vector<double> parseVector(const std::string & text)
{
  std::vector<double> v;
  std::string s = text;
  for (char & c : s) {
    if (c == '[' || c == ']' || c == ',') {
      c = ' ';
    }
  }
  std::istringstream in(s);
  double x = 0.0;
  while (in >> x) {
    v.push_back(x);
  }
  return v;
}

TEST(PrepareMapTool, LevelsAlignsAndBuildsALoadableBundle)
{
  TempDir tmp;
  const fs::path input = tmp.path() / "raw.pcd";
  const fs::path out = tmp.path() / "out";
  const fs::path log = tmp.path() / "log.txt";
  const auto raw = makeTiltedRoom(2.2, 2.0);  // 2.97 deg
  ASSERT_EQ(pcl::io::savePCDFileBinary(input.string(), raw), 0);

  ASSERT_EQ(
    run("--input \"" + input.string() + "\" --output \"" + out.string() +
    "\" --start-pose 1.0 0.5 0.3 > \"" + log.string() + "\" 2>&1"), 0) << slurp(log);

  ASSERT_TRUE(fs::exists(out / "prior.pcd"));
  ASSERT_TRUE(fs::exists(out / "bundle" / "bundle.yaml"));
  ASSERT_TRUE(fs::exists(out / "prepare_report.yaml"));

  // Summary and launch arguments.
  const std::string text = slurp(log);
  EXPECT_NE(text.find("relocalization:=small_gicp prior_map:=" + (out / "prior.pcd").string()), std::string::npos) << text;
  EXPECT_NE(text.find("map_bundle:=" + (out / "bundle").string()), std::string::npos) << text;
  EXPECT_NE(text.find("floor tilt corrected"), std::string::npos) << text;

  // prior.pcd is leveled, cleaned and moved to the start pose.
  pcl::PointCloud<pcl::PointXYZ> prior;
  ASSERT_EQ(pcl::io::loadPCDFile<pcl::PointXYZ>((out / "prior.pcd").string(), prior), 0);
  const auto prior_points = toPoints(prior);
  const FloorPlane floor = estimateFloorPlane(prior_points);
  EXPECT_LT(floor.tilt_rad / kDeg, 0.15);
  EXPECT_NEAR(floor.offset, -0.06, 0.02);
  Eigen::Vector2d lo(1e9, 1e9);
  Eigen::Vector2d hi(-1e9, -1e9);
  for (const auto & p : prior_points) {
    lo = lo.cwiseMin(Eigen::Vector2d(p.x(), p.y()));
    hi = hi.cwiseMax(Eigen::Vector2d(p.x(), p.y()));
  }
  EXPECT_NEAR(0.5 * (lo.x() + hi.x()), 1.0, 0.1);  // the room centre sits on the start pose
  EXPECT_NEAR(0.5 * (lo.y() + hi.y()), 0.5, 0.1);

  // The bundle loads and lives in the same frame as prior.pcd.
  const MapBundle bundle = loadMapBundle((out / "bundle").string());
  EXPECT_NEAR(bundle.ground_z, -0.06, 0.02);
  EXPECT_EQ(bundle.params.num_rings, 30);
  EXPECT_DOUBLE_EQ(bundle.params.max_radius, 15.0);
  EXPECT_GT(bundle.keyframes.size(), 50U);
  pcl::PointCloud<pcl::PointXYZ> bundle_map;
  ASSERT_EQ(pcl::io::loadPCDFile<pcl::PointXYZ>(bundle.map_pcd_path, bundle_map), 0);
  Eigen::Vector2d blo(1e9, 1e9);
  Eigen::Vector2d bhi(-1e9, -1e9);
  for (const auto & p : bundle_map) {
    blo = blo.cwiseMin(Eigen::Vector2d(p.x, p.y));
    bhi = bhi.cwiseMax(Eigen::Vector2d(p.x, p.y));
  }
  EXPECT_LT((blo - lo).norm(), 0.2);
  EXPECT_LT((bhi - hi).norm(), 0.2);

  // The report parses and agrees with what was done.
  const auto report = parseReport(slurp(out / "prepare_report.yaml"));
  ASSERT_TRUE(report.count("version"));
  EXPECT_EQ(report.at("version"), "1");
  EXPECT_NEAR(std::stod(report.at("floor.z")), -0.06, 0.02);
  EXPECT_NEAR(std::stod(report.at("floor.tilt_corrected_deg")), 2.97, 0.15);
  const auto xyz = parseVector(report.at("transform.xyz"));
  ASSERT_EQ(xyz.size(), 3U);
  EXPECT_NEAR(xyz[0], 1.0, 1e-6);
  EXPECT_NEAR(xyz[1], 0.5, 1e-6);
  EXPECT_NEAR(xyz[2], 0.0, 1e-6);
  const auto rpy = parseVector(report.at("transform.rpy_rad"));
  ASSERT_EQ(rpy.size(), 3U);
  EXPECT_NEAR(rpy[2], 0.3, 1e-3);
  EXPECT_NEAR(std::hypot(rpy[0], rpy[1]) / kDeg, 2.97, 0.15);
  EXPECT_EQ(std::stoul(report.at("counts.input")), raw.size());
  EXPECT_EQ(std::stoul(report.at("counts.prior_points")), prior.size());
  EXPECT_EQ(std::stoul(report.at("bundle.keyframes")), bundle.keyframes.size());
  EXPECT_EQ(parseVector(report.at("params.start_pose")).size(), 3U);
  EXPECT_NE(report.at("launch_args").find("map_bundle:=" + (out / "bundle").string()), std::string::npos);
  EXPECT_GT(std::stod(report.at("timings_s.total")), 0.0);
  EXPECT_EQ(parseVector(report.at("transform.matrix")).size(), 16U);

  // A non-empty output directory is refused without --overwrite, left untouched.
  const auto before = fs::last_write_time(out / "prior.pcd");
  EXPECT_NE(
    run("--input \"" + input.string() + "\" --output \"" + out.string() + "\" > /dev/null 2>&1"), 0);
  EXPECT_EQ(fs::last_write_time(out / "prior.pcd"), before);
  EXPECT_EQ(
    run("--input \"" + input.string() + "\" --output \"" + out.string() +
    "\" --overwrite --step 1.0 > /dev/null 2>&1"), 0);
  EXPECT_LT(loadMapBundle((out / "bundle").string()).keyframes.size(), bundle.keyframes.size());
}

TEST(PrepareMapTool, RejectsATiltedMapAndBadUsage)
{
  TempDir tmp;
  const fs::path input = tmp.path() / "raw.pcd";
  const fs::path out = tmp.path() / "out";
  const fs::path log = tmp.path() / "log.txt";
  ASSERT_EQ(pcl::io::savePCDFileBinary(input.string(), makeTiltedRoom(8.0, 7.0)), 0);  // 10.6 deg

  EXPECT_NE(
    run("--input \"" + input.string() + "\" --output \"" + out.string() + "\" > \"" + log.string() +
    "\" 2>&1"), 0);
  EXPECT_NE(slurp(log).find("tilted"), std::string::npos) << slurp(log);
  EXPECT_FALSE(fs::exists(out / "prior.pcd"));
  // ... unless the limit is raised.
  EXPECT_EQ(
    run("--input \"" + input.string() + "\" --output \"" + out.string() +
    "\" --max-tilt-deg 15 > /dev/null 2>&1"), 0);
  EXPECT_TRUE(fs::exists(out / "prior.pcd"));

  const std::string quiet = " > /dev/null 2>&1";
  EXPECT_NE(run("--output \"" + (tmp.path() / "x").string() + "\"" + quiet), 0);
  EXPECT_NE(run("--input \"" + input.string() + "\" --output x --bogus 1" + quiet), 0);
  EXPECT_NE(run("--input \"" + input.string() + "\" --output x --start-pose 1 2 --voxel 0.05" + quiet), 0);
  EXPECT_NE(
    run("--input \"" + (tmp.path() / "missing.pcd").string() + "\" --output \"" +
    (tmp.path() / "y").string() + "\"" + quiet), 0);
  EXPECT_EQ(run("--help" + quiet), 0);
}

// The onsite_map script with a fake ros2 that "saves" the map a moment after
// the service call returns: the script has to wait for the new file and must
// not use the stale one.
TEST(OnsiteMapScript, CallsSaveWaitsForTheNewFileAndPrepares)
{
  TempDir tmp;
  const fs::path good = tmp.path() / "good.pcd";
  const fs::path raw = tmp.path() / "lio" / "scan.pcd";
  const fs::path out = tmp.path() / "out";
  const fs::path bin = tmp.path() / "bin";
  const fs::path log = tmp.path() / "log.txt";
  const auto cloud = makeTiltedRoom(1.0, -1.5);
  ASSERT_EQ(pcl::io::savePCDFileBinary(good.string(), cloud), 0);
  fs::create_directories(raw.parent_path());
  fs::create_directories(bin);
  {
    std::ofstream stale(raw);
    stale << "this is not a PCD file (stale map)\n";
  }
  {
    std::ofstream ros2(bin / "ros2");
    ros2 << "#!/usr/bin/env bash\n"
         << "echo \"$@\" >> \"" << (tmp.path() / "ros2_calls.txt").string() << "\"\n"
         << "(sleep 1; cp \"" << good.string() << "\" \"" << raw.string() << ".tmp\" && mv \""
         << raw.string() << ".tmp\" \"" << raw.string() << "\") > /dev/null 2>&1 &\n"
         << "echo \"response: std_srvs.srv.Trigger_Response(success=True, message='saved')\"\n";
  }
  fs::permissions(bin / "ros2", fs::perms::owner_all);

  ::setenv("ONSITE_MAP_PREPARE", PREPARE_MAP_EXE, 1);
  const std::string path = std::string(::getenv("PATH") ? ::getenv("PATH") : "");
  ::setenv("PATH", (bin.string() + ":" + path).c_str(), 1);
  const std::string script = std::string("bash \"") + ONSITE_MAP_SCRIPT + "\" ";

  // A non-empty output directory is refused before the service is called.
  fs::create_directories(out);
  { std::ofstream(out / "old.txt") << "x"; }
  EXPECT_NE(
    std::system((script + "--raw \"" + raw.string() + "\" --output \"" + out.string() + "\" > /dev/null 2>&1").c_str()), 0);
  EXPECT_FALSE(fs::exists(tmp.path() / "ros2_calls.txt"));
  fs::remove_all(out);

  const int status = std::system(
    (script + "--raw \"" + raw.string() + "\" --timeout 30 --output \"" + out.string() +
    "\" --start-pose 0 0 0 > \"" + log.string() + "\" 2>&1").c_str());
  const std::string text = slurp(log);
  ASSERT_EQ(status, 0) << text;
  EXPECT_NE(slurp(tmp.path() / "ros2_calls.txt").find("service call /localization/save_map std_srvs/srv/Trigger"), std::string::npos);
  EXPECT_NE(text.find("total elapsed"), std::string::npos) << text;
  EXPECT_NE(text.find("map_bundle:="), std::string::npos) << text;
  pcl::PointCloud<pcl::PointXYZ> prior;
  ASSERT_EQ(pcl::io::loadPCDFile<pcl::PointXYZ>((out / "prior.pcd").string(), prior), 0);
  EXPECT_GT(prior.size(), 1000U);

  // --no-save uses the existing file; a missing file and --input are errors.
  fs::remove_all(out);
  EXPECT_EQ(
    std::system((script + "--no-save --raw \"" + good.string() + "\" --output \"" + out.string() + "\" > /dev/null 2>&1").c_str()), 0);
  EXPECT_NE(
    std::system((script + "--no-save --raw \"" + (tmp.path() / "none.pcd").string() + "\" --output \"" + (tmp.path() / "o2").string() + "\" > /dev/null 2>&1").c_str()), 0);
  EXPECT_NE(
    std::system((script + "--input x --output \"" + (tmp.path() / "o3").string() + "\" > /dev/null 2>&1").c_str()), 0);
  ::unsetenv("ONSITE_MAP_PREPARE");
  ::setenv("PATH", path.c_str(), 1);
}

}  // namespace
}  // namespace small_gicp_relocalization
