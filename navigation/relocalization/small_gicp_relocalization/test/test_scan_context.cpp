// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include <chrono>
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "small_gicp_relocalization/pose2.hpp"
#include "small_gicp_relocalization/scan_context.hpp"

namespace small_gicp_relocalization
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

// Rotates the cloud by `yaw` about the z axis (counter-clockwise).
std::vector<Eigen::Vector3f> rotated(const std::vector<Eigen::Vector3f> & cloud, double yaw)
{
  const float c = static_cast<float>(std::cos(yaw));
  const float s = static_cast<float>(std::sin(yaw));
  std::vector<Eigen::Vector3f> out;
  out.reserve(cloud.size());
  for (const auto & p : cloud) {
    out.emplace_back(c * p.x() - s * p.y(), s * p.x() + c * p.y(), p.z());
  }
  return out;
}

// A scene of a few wall segments of different heights, seen from the origin.
std::vector<Eigen::Vector3f> makeScene(unsigned seed)
{
  std::mt19937 rng(seed);
  std::uniform_real_distribution<float> pos(-25.0F, 25.0F);
  std::uniform_real_distribution<float> height(0.4F, 2.6F);
  std::vector<Eigen::Vector3f> cloud;
  for (int w = 0; w < 7; ++w) {
    const Eigen::Vector2f a(pos(rng), pos(rng));
    const Eigen::Vector2f b(pos(rng), pos(rng));
    const float h = height(rng);
    const int n = std::max(2, static_cast<int>((b - a).norm() / 0.1F));
    for (int i = 0; i <= n; ++i) {
      const Eigen::Vector2f p = a + (b - a) * (static_cast<float>(i) / static_cast<float>(n));
      cloud.emplace_back(p.x(), p.y(), h);
    }
  }
  return cloud;
}

// One point in the middle of every selected (ring, sector) cell: robust under
// rotations by multiples of the sector width.
std::vector<Eigen::Vector3f> cellCloud(
  const ScanContextParams & p, unsigned seed, int count)
{
  std::mt19937 rng(seed);
  std::uniform_int_distribution<int> ring(0, p.num_rings - 1);
  std::uniform_int_distribution<int> sector(0, p.num_sectors - 1);
  std::uniform_real_distribution<float> height(
    static_cast<float>(p.min_height) + 0.1F, static_cast<float>(p.max_height) - 0.1F);
  std::vector<Eigen::Vector3f> cloud;
  for (int i = 0; i < count; ++i) {
    const double r = (ring(rng) + 0.5) * p.max_radius / p.num_rings;
    const double th = (sector(rng) + 0.5) * 2.0 * kPi / p.num_sectors;
    cloud.emplace_back(
      static_cast<float>(r * std::cos(th)), static_cast<float>(r * std::sin(th)), height(rng));
  }
  return cloud;
}

double yawError(double a, double b)
{
  return std::abs(wrapAngle(a - b));
}

TEST(ScanContext, DeterministicAndEmptyCloud)
{
  const ScanContextParams p;
  const auto cloud = makeScene(1);
  const Descriptor a = makeScanContext(cloud, p);
  const Descriptor b = makeScanContext(cloud, p);
  ASSERT_EQ(a.rows(), p.num_rings);
  ASSERT_EQ(a.cols(), p.num_sectors);
  EXPECT_TRUE(a == b);
  EXPECT_GT(a.maxCoeff(), 0.0F);

  const Descriptor empty = makeScanContext({}, p);
  EXPECT_EQ(empty.rows(), p.num_rings);
  EXPECT_EQ(empty.cols(), p.num_sectors);
  EXPECT_EQ(empty.maxCoeff(), 0.0F);
  const DistanceResult d = scanContextDistance(empty, empty, p.search_ratio);
  EXPECT_DOUBLE_EQ(d.distance, 1.0);
  EXPECT_DOUBLE_EQ(scanContextDistance(a, empty, p.search_ratio).distance, 1.0);
  EXPECT_DOUBLE_EQ(scanContextDistanceFull(empty, a).distance, 1.0);
}

TEST(ScanContext, PointsOutsideBandOrRadiusAreIgnored)
{
  ScanContextParams p;
  const std::vector<Eigen::Vector3f> cloud{
    {3.0F, 0.0F, 0.05F},                  // floor, below min_height
    {3.0F, 0.0F, 5.0F},                   // above max_height
    {45.0F, 0.0F, 1.0F},                  // beyond max_radius
    {std::nanf(""), 0.0F, 1.0F},          // not finite
    {40.0F, 0.0F, 1.0F},                  // exactly max_radius: excluded
  };
  EXPECT_EQ(makeScanContext(cloud, p).maxCoeff(), 0.0F);
}

TEST(ScanContext, CellAssignmentUsesMaxHeightAndCounterClockwiseSectors)
{
  ScanContextParams p;  // 40 rings of 1 m, 90 sectors of 4 deg
  std::vector<Eigen::Vector3f> cloud;
  cloud.emplace_back(5.5F, 0.1F, 1.0F);   // ring 5, sector 0
  cloud.emplace_back(5.6F, 0.2F, 2.0F);   // same cell, higher
  cloud.emplace_back(0.0F, 10.5F, 1.5F);  // +y: azimuth 90 deg -> sector 22 (88..92)
  cloud.emplace_back(-7.5F, -0.1F, 0.5F);  // azimuth ~180.8 deg -> sector 45, ring 7
  const Descriptor d = makeScanContext(cloud, p);
  EXPECT_FLOAT_EQ(d(5, 0), 2.0F);
  EXPECT_FLOAT_EQ(d(10, 22), 1.5F);
  EXPECT_FLOAT_EQ(d(7, 45), 0.5F);
  int occupied = 0;
  for (Eigen::Index i = 0; i < d.size(); ++i) {
    occupied += d.data()[i] > 0.0F ? 1 : 0;
  }
  EXPECT_EQ(occupied, 3);

  // Keys are row / column means.
  const Eigen::VectorXf rk = ringKey(d);
  const Eigen::VectorXf sk = sectorKey(d);
  ASSERT_EQ(rk.size(), p.num_rings);
  ASSERT_EQ(sk.size(), p.num_sectors);
  EXPECT_NEAR(rk[5], 2.0F / static_cast<float>(p.num_sectors), 1e-6F);
  EXPECT_NEAR(rk[10], 1.5F / static_cast<float>(p.num_sectors), 1e-6F);
  EXPECT_NEAR(sk[0], 2.0F / static_cast<float>(p.num_rings), 1e-6F);
  EXPECT_NEAR(sk[45], 0.5F / static_cast<float>(p.num_rings), 1e-6F);
  EXPECT_NEAR(rk.sum() * p.num_sectors, d.sum(), 1e-4F);
  EXPECT_NEAR(sk.sum() * p.num_rings, d.sum(), 1e-4F);
}

TEST(ScanContext, RingBlurSmoothsAdjacentRingsAndKeepsYawRecovery)
{
  Descriptor d = Descriptor::Zero(5, 4);
  d(0, 0) = 1.0F;
  d(2, 1) = 1.0F;
  d(4, 2) = 1.0F;
  const Descriptor b = blurRings(d, 0.25);
  EXPECT_FLOAT_EQ(b(0, 0), 0.75F);  // edge: missing neighbour replaced by itself
  EXPECT_FLOAT_EQ(b(1, 0), 0.25F);
  EXPECT_FLOAT_EQ(b(1, 1), 0.25F);
  EXPECT_FLOAT_EQ(b(2, 1), 0.5F);
  EXPECT_FLOAT_EQ(b(3, 1), 0.25F);
  EXPECT_FLOAT_EQ(b(4, 2), 0.75F);
  EXPECT_TRUE(blurRings(d, 0.0) == d);
  EXPECT_FLOAT_EQ(blurRings(Descriptor::Zero(5, 4), 0.25).maxCoeff(), 0.0F);
  EXPECT_THROW(blurRings(d, 0.6), std::invalid_argument);

  // A feature that moved to the neighbouring ring: complete mismatch without
  // blur, a partial match with it.
  Descriptor a = Descriptor::Zero(6, 8);
  Descriptor c = Descriptor::Zero(6, 8);
  for (int j = 0; j < 8; ++j) {
    a(2, j) = 1.0F;
    c(3, j) = 1.0F;
  }
  EXPECT_NEAR(scanContextDistanceFull(a, c, 0.0).distance, 1.0, 1e-9);
  const double blurred = scanContextDistanceFull(a, c, 0.25).distance;
  EXPECT_GT(blurred, 0.0);
  EXPECT_LT(blurred, 0.5);

  // Yaw convention unchanged with the blur.
  const ScanContextParams p;
  const double width = sectorWidth(p.num_sectors);
  const auto map_scan = makeScene(2);
  const Descriptor candidate = makeScanContext(map_scan, p);
  for (const double psi : {-2.5, -0.4, 1.3, 3.0}) {
    const Descriptor query = makeScanContext(rotated(map_scan, -psi), p);
    const DistanceResult r = scanContextDistance(query, candidate, p.search_ratio, p.ring_blur);
    EXPECT_LE(yawError(yawFromShift(r.shift, p.num_sectors), psi), width) << psi;
  }
}

TEST(ScanContext, InvalidParametersAreRejected)
{
  ScanContextParams p;
  p.num_rings = 0;
  EXPECT_THROW(makeScanContext({}, p), std::invalid_argument);
  p = ScanContextParams{};
  p.max_height = p.min_height;
  EXPECT_THROW(makeScanContext({}, p), std::invalid_argument);
  p = ScanContextParams{};
  p.max_radius = -1.0;
  EXPECT_THROW(makeScanContext({}, p), std::invalid_argument);
  const Descriptor a = Descriptor::Ones(4, 5);
  const Descriptor b = Descriptor::Ones(4, 6);
  EXPECT_THROW(scanContextDistance(a, b, 0.1), std::invalid_argument);
  EXPECT_THROW(scanContextDistanceFull(a, b), std::invalid_argument);
  EXPECT_THROW(scanContextDistance(a, a, 1.5), std::invalid_argument);
}

TEST(ScanContext, IdenticalDescriptorsHaveZeroDistanceAndShift)
{
  const ScanContextParams p;
  const Descriptor d = makeScanContext(makeScene(3), p);
  const DistanceResult r = scanContextDistance(d, d, p.search_ratio);
  EXPECT_NEAR(r.distance, 0.0, 1e-6);
  EXPECT_EQ(r.shift, 0);
}

// The crucial convention: the candidate is the yaw-0 map-frame scan, the query
// is the robot-frame scan of a robot with map yaw psi, i.e. the candidate
// cloud rotated by -psi. The recovered yaw must equal psi.
TEST(ScanContext, YawRecoveryMatchesRobotYawConvention)
{
  const ScanContextParams p;
  const double width = sectorWidth(p.num_sectors);
  const std::vector<double> yaws{
    0.0, 0.3, -0.3, 1.0, -1.0, 2.0, -2.0, 3.0, -3.0, kPi - 0.01, -kPi + 0.01, 0.5 * kPi,
    -0.5 * kPi};
  for (unsigned seed = 1; seed <= 3; ++seed) {
    const auto map_scan = makeScene(seed);
    const Descriptor candidate = makeScanContext(map_scan, p);
    for (const double psi : yaws) {
      const Descriptor query = makeScanContext(rotated(map_scan, -psi), p);
      const DistanceResult fast = scanContextDistance(query, candidate, p.search_ratio);
      const DistanceResult full = scanContextDistanceFull(query, candidate);
      const double yaw_fast = yawFromShift(fast.shift, p.num_sectors);
      const double yaw_full = yawFromShift(full.shift, p.num_sectors);
      EXPECT_LE(yawError(yaw_full, psi), width) << "full seed " << seed << " yaw " << psi;
      EXPECT_LE(yawError(yaw_fast, psi), width) << "fast seed " << seed << " yaw " << psi;
      EXPECT_LT(full.distance, 0.25) << "seed " << seed << " yaw " << psi;
      EXPECT_LE(full.distance, fast.distance + 1e-9);
    }
  }
}

TEST(ScanContext, RotatingTheCloudByThetaGivesNegativeYaw)
{
  // Documented sign: rotating the scene by +theta => shift * width == -theta.
  const ScanContextParams p;
  const auto scene = makeScene(5);
  const Descriptor base = makeScanContext(scene, p);
  const double theta = 0.8;
  const Descriptor turned = makeScanContext(rotated(scene, theta), p);
  const DistanceResult r = scanContextDistanceFull(turned, base);
  EXPECT_LE(yawError(yawFromShift(r.shift, p.num_sectors), -theta), sectorWidth(p.num_sectors));
}

TEST(ScanContext, ExactSectorRotationsAreInvariant)
{
  const ScanContextParams p;
  const double width = sectorWidth(p.num_sectors);
  const auto cloud = cellCloud(p, 11, 600);
  const Descriptor base = makeScanContext(cloud, p);
  for (const int k : {1, 7, 23, 45, 46, 60, 89}) {
    const Descriptor turned = makeScanContext(rotated(cloud, k * width), p);
    const DistanceResult full = scanContextDistanceFull(turned, base);
    EXPECT_NEAR(full.distance, 0.0, 1e-4) << "k=" << k;
    // turned = base rotated by +k sectors => shift = -k mod S
    EXPECT_EQ(full.shift, (p.num_sectors - k) % p.num_sectors) << "k=" << k;
    // The coarse + fine search needs the true shift inside its window around
    // the sector-key alignment, which holds for exact rotations.
    const DistanceResult fast = scanContextDistance(turned, base, p.search_ratio);
    EXPECT_NEAR(fast.distance, 0.0, 1e-4) << "k=" << k;
    EXPECT_EQ(fast.shift, full.shift) << "k=" << k;
  }
}

TEST(ScanContext, ArbitraryRotationsStayCloseDifferentScenesFarApart)
{
  const ScanContextParams p;
  double max_same = 0.0;
  double min_diff = 1.0;
  for (unsigned seed = 1; seed <= 6; ++seed) {
    const auto scene = makeScene(seed);
    const Descriptor base = makeScanContext(scene, p);
    for (const double theta : {0.37, -1.11, 2.5, -2.9}) {
      const Descriptor turned = makeScanContext(rotated(scene, theta), p);
      max_same = std::max(max_same, scanContextDistance(turned, base, p.search_ratio).distance);
    }
    const Descriptor other = makeScanContext(makeScene(seed + 100), p);
    min_diff = std::min(min_diff, scanContextDistanceFull(other, base).distance);
  }
  std::cout << "[ INFO ] rotated copies: max distance " << max_same
            << ", different scenes: min distance " << min_diff << std::endl;
  EXPECT_LT(max_same, 0.25);
  EXPECT_GT(min_diff, 0.45);
  EXPECT_GT(min_diff, 2.0 * max_same);
}

TEST(ScanContext, DistanceIsInUnitRange)
{
  const ScanContextParams p;
  for (unsigned seed = 1; seed <= 5; ++seed) {
    const Descriptor a = makeScanContext(makeScene(seed), p);
    const Descriptor b = makeScanContext(makeScene(seed + 7), p);
    const DistanceResult r = scanContextDistance(a, b, p.search_ratio);
    EXPECT_GE(r.distance, 0.0);
    EXPECT_LE(r.distance, 1.0);
    EXPECT_GE(r.shift, 0);
    EXPECT_LT(r.shift, p.num_sectors);
  }
}

TEST(ScanContext, YawFromShiftWraps)
{
  const int s = 90;
  EXPECT_NEAR(yawFromShift(0, s), 0.0, 1e-12);
  EXPECT_NEAR(yawFromShift(10, s), 10 * 2.0 * kPi / s, 1e-12);
  EXPECT_NEAR(yawFromShift(80, s), -10 * 2.0 * kPi / s, 1e-12);
  EXPECT_NEAR(std::abs(yawFromShift(45, s)), kPi, 1e-9);
}

TEST(ScanContext, BuildPerformanceSmoke)
{
  const ScanContextParams p;
  std::mt19937 rng(7);
  std::uniform_real_distribution<float> xy(-30.0F, 30.0F);
  std::uniform_real_distribution<float> z(0.0F, 3.5F);
  std::vector<Eigen::Vector3f> cloud;
  for (int i = 0; i < 20000; ++i) {
    cloud.emplace_back(xy(rng), xy(rng), z(rng));
  }
  double best = 1e9;
  for (int rep = 0; rep < 5; ++rep) {
    const auto t0 = std::chrono::steady_clock::now();
    const Descriptor d = makeScanContext(cloud, p);
    const double ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    best = std::min(best, ms);
    ASSERT_GT(d.maxCoeff(), 0.0F);
  }
  std::cout << "[ INFO ] descriptor from 20k points: " << best << " ms (best of 5)" << std::endl;
  EXPECT_LT(best, 50.0);  // loose; ~1 ms expected in a release build
}

}  // namespace
}  // namespace small_gicp_relocalization
