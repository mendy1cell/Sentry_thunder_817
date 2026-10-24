// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "small_gicp_relocalization/map_preparation.hpp"

namespace small_gicp_relocalization
{
namespace
{

constexpr double kDeg = 0.017453292519943295;

// 28 x 15 m arena in the level frame: floor at z = floor_z, 1.5 m walls, two
// 1 m boxes (0.8 m high), Gaussian noise.
std::vector<Eigen::Vector3f> makeLevelArena(double floor_z, double sigma, unsigned seed)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0.0, sigma);
  std::vector<Eigen::Vector3f> pts;
  const auto add = [&](double x, double y, double z) {
      pts.emplace_back(
        static_cast<float>(x + noise(rng)), static_cast<float>(y + noise(rng)),
        static_cast<float>(z + noise(rng)));
    };
  for (double x = -14.0; x <= 14.0; x += 0.05) {
    for (double y = -7.5; y <= 7.5; y += 0.05) {
      add(x, y, floor_z);
    }
  }
  for (double z = floor_z + 0.05; z <= floor_z + 1.5; z += 0.05) {
    for (double t = -14.0; t <= 14.0; t += 0.05) {
      add(t, -7.5, z);
      add(t, 7.5, z);
    }
    for (double t = -7.5; t <= 7.5; t += 0.05) {
      add(-14.0, t, z);
      add(14.0, t, z);
    }
  }
  const double boxes[2][2] = {{4.0, 2.0}, {-5.0, -3.0}};
  for (const auto & b : boxes) {
    for (double u = 0.0; u <= 1.0; u += 0.05) {
      for (double z = floor_z + 0.05; z <= floor_z + 0.8; z += 0.05) {
        add(b[0] + u, b[1], z);
        add(b[0] + u, b[1] + 1.0, z);
        add(b[0], b[1] + u, z);
        add(b[0] + 1.0, b[1] + u, z);
      }
      for (double v = 0.0; v <= 1.0; v += 0.05) {
        add(b[0] + u, b[1] + v, floor_z + 0.8);
      }
    }
  }
  return pts;
}

// Pose of the LIO frame relative to the level frame: ZYX with yaw 0 (the start
// heading is the robot heading), p_lio = Q^T p_level.
Eigen::Matrix3d tiltRotation(double roll_deg, double pitch_deg)
{
  return (Eigen::AngleAxisd(pitch_deg * kDeg, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(roll_deg * kDeg, Eigen::Vector3d::UnitX())).toRotationMatrix();
}

std::vector<Eigen::Vector3f> toLio(const std::vector<Eigen::Vector3f> & level, const Eigen::Matrix3d & q)
{
  std::vector<Eigen::Vector3f> out;
  out.reserve(level.size());
  for (const auto & p : level) {
    out.emplace_back((q.transpose() * p.cast<double>()).cast<float>());
  }
  return out;
}

double angleBetween(const Eigen::Matrix3d & a, const Eigen::Matrix3d & b)
{
  return Eigen::AngleAxisd(a * b.transpose()).angle();
}

TEST(LevelingRotation, MapsNormalToUpWithoutYaw)
{
  const Eigen::Vector3d n = (tiltRotation(2.2, 2.0).transpose() * Eigen::Vector3d::UnitZ());
  const Eigen::Matrix3d r = levelingRotation(n);
  EXPECT_LT((r * n - Eigen::Vector3d::UnitZ()).norm(), 1e-12);
  EXPECT_NEAR(rollPitchYaw(r).z(), 0.0, 1e-12);
  EXPECT_LT(angleBetween(r, tiltRotation(2.2, 2.0)), 1e-9);
  EXPECT_TRUE(levelingRotation(Eigen::Vector3d::UnitZ()).isApprox(Eigen::Matrix3d::Identity()));
}

TEST(FloorPlane, FindsATiltedFloorInAnArenaWithWallsBoxesAndNoise)
{
  const Eigen::Matrix3d q = tiltRotation(2.2, 2.0);
  const auto lio = toLio(makeLevelArena(-0.06, 0.01, 1U), q);
  const FloorPlane plane = estimateFloorPlane(lio);
  const Eigen::Vector3d expected_normal = q.transpose() * Eigen::Vector3d::UnitZ();
  EXPECT_LT(std::acos(plane.normal.dot(expected_normal)) / kDeg, 0.1);
  EXPECT_NEAR(plane.offset, -0.06, 0.01);
  EXPECT_GT(plane.normal.z(), 0.0);
  EXPECT_NEAR(plane.tilt_rad / kDeg, 2.97, 0.1);
  EXPECT_GT(plane.inlier_fraction, 0.4);
  EXPECT_LT(plane.rms, 0.02);
}

TEST(FloorPlane, IsDeterministic)
{
  const auto lio = toLio(makeLevelArena(-0.06, 0.01, 2U), tiltRotation(1.0, -2.0));
  const FloorPlane a = estimateFloorPlane(lio);
  const FloorPlane b = estimateFloorPlane(lio);
  EXPECT_EQ(a.normal, b.normal);
  EXPECT_EQ(a.offset, b.offset);
  EXPECT_EQ(a.inliers, b.inliers);
}

TEST(FloorPlane, NoFloorIsAnError)
{
  // Only a wall: no near-horizontal plane.
  std::vector<Eigen::Vector3f> wall;
  for (float x = 0.0F; x < 10.0F; x += 0.05F) {
    for (float z = 0.0F; z < 2.0F; z += 0.05F) {
      wall.emplace_back(x, 0.0F, z);
    }
  }
  EXPECT_THROW(estimateFloorPlane(wall), std::runtime_error);
  EXPECT_THROW(estimateFloorPlane({}), std::invalid_argument);
  FloorEstimationParams bad;
  bad.band = -1.0;
  EXPECT_THROW(estimateFloorPlane(wall, bad), std::invalid_argument);
}

TEST(PrepareMap, LevelsAboutTheOriginAndKeepsXyAndYaw)
{
  const Eigen::Matrix3d q = tiltRotation(2.2, 2.0);
  auto lio = toLio(makeLevelArena(-0.06, 0.01, 3U), q);
  // Ghost points below the floor and above the ceiling, and isolated outliers.
  std::size_t ghosts = 0;
  for (int i = 0; i < 40; ++i) {
    const float x = -10.0F + 0.5F * static_cast<float>(i);
    lio.push_back((q.transpose() * Eigen::Vector3d(x, 1.0, -1.5)).cast<float>());
    lio.push_back((q.transpose() * Eigen::Vector3d(x, -1.0, 6.0)).cast<float>());
    ghosts += 2;
  }
  std::size_t isolated = 0;
  for (int i = 0; i < 30; ++i) {
    const double x = -12.0 + 0.8 * i;
    const double y = (i % 2 == 0) ? 3.3 : -2.7;
    lio.push_back((q.transpose() * Eigen::Vector3d(x, y, 1.0 + 0.1 * (i % 5))).cast<float>());
    ++isolated;
  }

  const PreparedMap prepared = prepareMap(lio);
  EXPECT_LT(angleBetween(prepared.transform.rotation(), q) / kDeg, 0.1);
  EXPECT_NEAR(prepared.tilt_corrected_rad / kDeg, 2.97, 0.1);
  EXPECT_NEAR(prepared.floor_z, -0.06, 0.01);
  // The origin and the heading of the start pose do not move.
  EXPECT_LT(prepared.transform.translation().norm(), 1e-12);
  EXPECT_LT(std::abs(rollPitchYaw(prepared.transform.rotation()).z()) / kDeg, 0.1);

  // Leveled: the floor of the prepared cloud is horizontal and at floor_z.
  const FloorPlane after = estimateFloorPlane(prepared.points);
  EXPECT_LT(after.tilt_rad / kDeg, 0.1);
  EXPECT_NEAR(after.offset, prepared.floor_z, 0.01);

  // Crop and outliers.
  EXPECT_GE(prepared.counts.cropped, ghosts - 4U);
  EXPECT_GE(prepared.counts.outliers, isolated - 4U);
  EXPECT_EQ(prepared.counts.output, prepared.points.size());
  for (const auto & p : prepared.points) {
    EXPECT_GE(p.z(), prepared.floor_z - 0.3 - 1e-4);
    EXPECT_LE(p.z(), prepared.floor_z + 4.0 + 1e-4);
  }
  // The walls survive the outlier filter (the arena is 28 m long).
  double max_x = -1e9;
  for (const auto & p : prepared.points) {
    max_x = std::max<double>(max_x, p.x());
  }
  EXPECT_NEAR(max_x, 14.0, 0.1);
  EXPECT_GT(prepared.timings.total_seconds, 0.0);
}

TEST(PrepareMap, StartPoseMovesTheOriginAndRoundTrips)
{
  const Eigen::Matrix3d q = tiltRotation(-1.5, 2.5);
  const auto lio = toLio(makeLevelArena(-0.06, 0.005, 4U), q);

  MapPreparationParams keep;
  keep.voxel = 0.0;
  keep.outlier_radius = 0.0;
  keep.z_min = -100.0;
  keep.z_max = 100.0;
  const PreparedMap base = prepareMap(lio, keep);
  ASSERT_EQ(base.points.size(), lio.size());

  MapPreparationParams moved = keep;
  moved.start_x = 3.0;
  moved.start_y = -2.0;
  moved.start_yaw = 0.7;
  const PreparedMap shifted = prepareMap(lio, moved);
  ASSERT_EQ(shifted.points.size(), lio.size());

  // The LIO origin lands on the start pose, the heading becomes the start yaw.
  EXPECT_LT((shifted.transform * Eigen::Vector3d::Zero() - Eigen::Vector3d(3.0, -2.0, 0.0)).norm(), 1e-12);
  EXPECT_NEAR(rollPitchYaw(shifted.transform.rotation()).z(), 0.7, 1e-3);
  EXPECT_NEAR(shifted.floor_z, base.floor_z, 1e-9);

  // Same cloud as the default, moved by the planar start pose.
  const Eigen::Isometry3d planar = shifted.transform * base.transform.inverse();
  EXPECT_LT((planar.translation() - Eigen::Vector3d(3.0, -2.0, 0.0)).norm(), 1e-9);
  EXPECT_NEAR(Eigen::AngleAxisd(planar.rotation()).angle(), 0.7, 1e-9);
  EXPECT_NEAR(Eigen::AngleAxisd(planar.rotation()).axis().z(), 1.0, 1e-9);
  double worst = 0.0;
  for (std::size_t i = 0; i < lio.size(); i += 17) {
    worst = std::max(worst, (shifted.points[i].cast<double>() - planar * base.points[i].cast<double>()).norm());
    // Round trip with the reported transform.
    worst = std::max(
      worst, (shifted.transform.inverse() * shifted.points[i].cast<double>() - lio[i].cast<double>()).norm());
  }
  EXPECT_LT(worst, 1e-3);
}

TEST(RemoveRadiusOutliers, RemovesIsolatedPointsAndKeepsSparseWalls)
{
  std::vector<Eigen::Vector3f> pts;
  // A sparse wall: one line of points, 8 cm apart (3 neighbours within 0.3 m at the ends).
  for (int i = 0; i < 126; ++i) {
    pts.emplace_back(-5.0F + 0.08F * static_cast<float>(i), 2.0F, 0.5F);
  }
  const std::size_t wall = pts.size();
  // A small cluster across the origin cell borders (negative coordinates).
  for (int i = 0; i < 5; ++i) {
    pts.emplace_back(-0.02F + 0.01F * static_cast<float>(i), -0.01F, 0.0F);
  }
  const std::size_t cluster = 5;
  // Isolated points: far from everything and from each other, plus a pair.
  pts.emplace_back(10.0F, 10.0F, 1.0F);
  pts.emplace_back(-10.0F, 7.0F, 3.0F);
  pts.emplace_back(0.0F, -6.0F, 0.2F);
  pts.emplace_back(8.0F, -6.0F, 0.2F);
  pts.emplace_back(8.1F, -6.0F, 0.2F);  // only one neighbour

  std::size_t removed = 0;
  const auto kept = removeRadiusOutliers(pts, 0.3, 3, &removed);
  EXPECT_EQ(removed, 5U);
  ASSERT_EQ(kept.size(), wall + cluster);
  // Order preserved.
  for (std::size_t i = 0; i < kept.size(); ++i) {
    EXPECT_EQ(kept[i], pts[i]);
  }
  // Off switches.
  EXPECT_EQ(removeRadiusOutliers(pts, 0.0, 3).size(), pts.size());
  EXPECT_EQ(removeRadiusOutliers(pts, 0.3, 0).size(), pts.size());
  EXPECT_TRUE(removeRadiusOutliers({}, 0.3, 3).empty());
}

TEST(PrepareMap, RejectsATiltAboveTheLimit)
{
  const auto lio = toLio(makeLevelArena(-0.06, 0.01, 5U), tiltRotation(8.0, 7.0));  // 10.6 deg
  try {
    prepareMap(lio);
    FAIL() << "a 10.6 deg tilt must be rejected with the default 10 deg limit";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("tilted"), std::string::npos) << e.what();
    EXPECT_NE(std::string(e.what()).find("10"), std::string::npos) << e.what();
  }
  // Within a larger limit the same map is leveled.
  MapPreparationParams loose;
  loose.max_tilt_rad = 15.0 * kDeg;
  const PreparedMap prepared = prepareMap(lio, loose);
  EXPECT_NEAR(prepared.tilt_corrected_rad / kDeg, 10.6, 0.15);
  EXPECT_LT(estimateFloorPlane(prepared.points).tilt_rad / kDeg, 0.15);
  // 9 deg is accepted with the default.
  EXPECT_NO_THROW(prepareMap(toLio(makeLevelArena(-0.06, 0.01, 6U), tiltRotation(6.0, 6.7))));
}

TEST(PrepareMap, RejectsBadInput)
{
  const auto lio = toLio(makeLevelArena(-0.06, 0.01, 7U), tiltRotation(1.0, 1.0));
  MapPreparationParams p;
  p.z_min = 1.0;
  p.z_max = 0.5;
  EXPECT_THROW(prepareMap(lio, p), std::invalid_argument);
  p = MapPreparationParams{};
  p.voxel = -1.0;
  EXPECT_THROW(prepareMap(lio, p), std::invalid_argument);
  p = MapPreparationParams{};
  p.start_yaw = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(prepareMap(lio, p), std::invalid_argument);
  p = MapPreparationParams{};
  p.max_tilt_rad = 0.0;
  EXPECT_THROW(prepareMap(lio, p), std::invalid_argument);
  EXPECT_THROW(prepareMap({}), std::invalid_argument);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  EXPECT_THROW(prepareMap({Eigen::Vector3f(nan, 0.0F, 0.0F)}), std::invalid_argument);
}

TEST(PrepareMap, NonFinitePointsAreDropped)
{
  auto lio = toLio(makeLevelArena(-0.06, 0.01, 8U), tiltRotation(1.0, 1.0));
  const float inf = std::numeric_limits<float>::infinity();
  lio.emplace_back(inf, 0.0F, 0.0F);
  lio.emplace_back(0.0F, std::numeric_limits<float>::quiet_NaN(), 0.0F);
  const PreparedMap prepared = prepareMap(lio);
  EXPECT_EQ(prepared.counts.input, lio.size());
  EXPECT_EQ(prepared.counts.finite, lio.size() - 2U);
}

}  // namespace
}  // namespace small_gicp_relocalization
