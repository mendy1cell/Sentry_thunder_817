// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <unordered_map>
#include <vector>

#include <gtest/gtest.h>

#include "small_gicp_relocalization/bundle_builder.hpp"
#include "small_gicp_relocalization/descriptor_search.hpp"
#include "small_gicp_relocalization/global_reloc.hpp"
#include "small_gicp_relocalization/map_bundle.hpp"
#include "small_gicp_relocalization/pose2.hpp"
#include "small_gicp_relocalization/scan_context.hpp"
#include "small_gicp_relocalization/self_map.hpp"

namespace small_gicp_relocalization
{
namespace
{

using Cloud = std::vector<Eigen::Vector3f>;
constexpr double kPi = 3.14159265358979323846;

double secondsSince(const std::chrono::steady_clock::time_point & t0)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}

// ---------------------------------------------------------------- small scans

// n points on a circle of `radius` around (cx, cy), heights 0.3 .. 1.7 m.
Cloud ringScan(double cx, double cy, int n, double radius = 6.0)
{
  Cloud c;
  c.reserve(static_cast<std::size_t>(n));
  for (int i = 0; i < n; ++i) {
    const double a = 2.0 * kPi * i / n;
    c.emplace_back(
      static_cast<float>(cx + radius * std::cos(a)), static_cast<float>(cy + radius * std::sin(a)),
      static_cast<float>(0.3 + 0.2 * (i % 8)));
  }
  return c;
}

SelfMapParams smallParams()
{
  SelfMapParams p;
  p.min_keyframe_points = 300;
  return p;
}

// ---------------------------------------------------------------- params

TEST(SelfMapParamsTest, DefaultsAreValidAndDocumented)
{
  const SelfMapParams p;
  EXPECT_NO_THROW(validateSelfMapParams(p));
  EXPECT_DOUBLE_EQ(p.keyframe_distance_m, 1.0);
  EXPECT_DOUBLE_EQ(p.keyframe_yaw_rad, 0.52);
  EXPECT_EQ(p.min_keyframe_points, 300);
  EXPECT_EQ(p.max_keyframes, 600);
  EXPECT_DOUBLE_EQ(p.map_voxel_m, 0.15);
  EXPECT_EQ(p.max_map_points, 200000);
  EXPECT_EQ(p.scan_context.num_rings, 30);
  EXPECT_EQ(p.scan_context.num_sectors, 90);
  EXPECT_DOUBLE_EQ(p.scan_context.max_radius, 15.0);
  EXPECT_DOUBLE_EQ(p.query_voxel_m, 0.2);
  EXPECT_NO_THROW(SelfMapBuilder{p});
}

TEST(SelfMapParamsTest, InvalidParamsThrow)
{
  const auto throws = [](auto && mutate) {
      SelfMapParams p;
      mutate(p);
      EXPECT_THROW(validateSelfMapParams(p), std::invalid_argument);
      EXPECT_THROW(SelfMapBuilder{p}, std::invalid_argument);
    };
  static const double nan = std::numeric_limits<double>::quiet_NaN();
  throws([](SelfMapParams & p) {p.keyframe_distance_m = 0.0;});
  throws([](SelfMapParams & p) {p.keyframe_distance_m = nan;});
  throws([](SelfMapParams & p) {p.keyframe_yaw_rad = -0.1;});
  throws([](SelfMapParams & p) {p.min_keyframe_points = 0;});
  throws([](SelfMapParams & p) {p.max_keyframes = 0;});
  throws([](SelfMapParams & p) {p.map_voxel_m = 0.0;});
  throws([](SelfMapParams & p) {p.max_map_points = 0;});
  throws([](SelfMapParams & p) {p.query_voxel_m = -1.0;});
  throws([](SelfMapParams & p) {p.height_offset = nan;});
  throws([](SelfMapParams & p) {p.ground_z = std::numeric_limits<double>::infinity();});
  throws([](SelfMapParams & p) {p.scan_context.num_rings = 0;});
  throws([](SelfMapParams & p) {p.scan_context.max_radius = -1.0;});
}

// ---------------------------------------------------------------- keyframes

TEST(SelfMapKeyframeTest, FirstScanIsAKeyframeAndNearbyOnesAreNot)
{
  SelfMapBuilder b(smallParams());
  EXPECT_EQ(b.keyframeCount(), 0U);
  EXPECT_EQ(b.version(), 0U);
  EXPECT_TRUE(b.addScan({0.0, 0.0, 0.0}, ringScan(0, 0, 4000), 0.0));
  EXPECT_EQ(b.keyframeCount(), 1U);
  EXPECT_EQ(b.version(), 1U);
  // Same place, 0.9 m, small yaw: no keyframe, nothing changes.
  EXPECT_FALSE(b.addScan({0.0, 0.0, 0.0}, ringScan(0, 0, 4000), 0.0));
  EXPECT_FALSE(b.addScan({0.9, 0.0, 0.0}, ringScan(0.9, 0, 4000), 0.0));
  EXPECT_FALSE(b.addScan({0.0, 0.0, 0.51}, ringScan(0, 0, 4000), 0.0));
  EXPECT_EQ(b.keyframeCount(), 1U);
  EXPECT_EQ(b.version(), 1U);
  EXPECT_EQ(b.stats().rejected_not_keyframe, 3U);
  EXPECT_EQ(b.stats().scans_seen, 4U);
}

TEST(SelfMapKeyframeTest, DistanceYawAndWrapAround)
{
  SelfMapBuilder b(smallParams());
  ASSERT_TRUE(b.addScan({0.0, 0.0, 0.0}, ringScan(0, 0, 4000), 0.0));
  // Distance >= 1.0 (the test point is exactly at the limit: >=).
  EXPECT_TRUE(b.addScan({1.0, 0.0, 0.0}, ringScan(1, 0, 4000), 0.0));
  // Yaw alone: 0.53 rad >= 0.52 from the last keyframe (yaw 0.0).
  EXPECT_TRUE(b.addScan({1.0, 0.0, 0.53}, ringScan(1, 0, 4000), 0.0));
  EXPECT_EQ(b.keyframeCount(), 3U);
  // Wrap around: the last keyframe has yaw 0.53, a yaw of 0.53 - 2 pi + 0.1 is
  // only 0.1 rad away.
  EXPECT_FALSE(b.addScan({1.0, 0.0, 0.53 + 0.1 - 2.0 * kPi}, ringScan(1, 0, 4000), 0.0));
  // ... and +pi apart across the wrap is a keyframe.
  EXPECT_TRUE(b.addScan({1.0, 0.0, 0.53 - kPi}, ringScan(1, 0, 4000), 0.0));
  EXPECT_EQ(b.keyframeCount(), 4U);
}

TEST(SelfMapKeyframeTest, DistanceIsMeasuredFromTheLastKeyframeNotTheLastScan)
{
  SelfMapBuilder b(smallParams());
  ASSERT_TRUE(b.addScan({0.0, 0.0, 0.0}, ringScan(0, 0, 4000), 0.0));
  EXPECT_FALSE(b.addScan({0.4, 0.0, 0.0}, ringScan(0.4, 0, 4000), 0.0));
  EXPECT_FALSE(b.addScan({0.8, 0.0, 0.0}, ringScan(0.8, 0, 4000), 0.0));
  EXPECT_TRUE(b.addScan({1.2, 0.0, 0.0}, ringScan(1.2, 0, 4000), 0.0));
  EXPECT_FALSE(b.addScan({1.6, 0.0, 0.0}, ringScan(1.6, 0, 4000), 0.0));
  EXPECT_FALSE(b.addScan({2.0, 0.0, 0.0}, ringScan(2.0, 0, 4000), 0.0));
  EXPECT_TRUE(b.addScan({2.3, 0.0, 0.0}, ringScan(2.3, 0, 4000), 0.0));
  EXPECT_EQ(b.keyframeCount(), 3U);
}

TEST(SelfMapKeyframeTest, TooFewPointsAreRejectedAndDoNotConsumeTheFirstScan)
{
  SelfMapBuilder b(smallParams());
  EXPECT_FALSE(b.addScan({0.0, 0.0, 0.0}, ringScan(0, 0, 100), 0.0));
  EXPECT_FALSE(b.addScan({0.0, 0.0, 0.0}, Cloud{}, 0.0));
  EXPECT_EQ(b.keyframeCount(), 0U);
  EXPECT_EQ(b.version(), 0U);
  EXPECT_EQ(b.pointCount(), 0U);
  EXPECT_EQ(b.stats().rejected_few_points, 2U);
  // The same place with enough points is still "the first scan".
  EXPECT_TRUE(b.addScan({0.0, 0.0, 0.0}, ringScan(0, 0, 4000), 0.0));
  // A rejected candidate does not move the reference keyframe.
  EXPECT_FALSE(b.addScan({5.0, 0.0, 0.0}, ringScan(5, 0, 100), 0.0));
  EXPECT_EQ(b.keyframeCount(), 1U);
  EXPECT_TRUE(b.addScan({5.0, 0.0, 0.0}, ringScan(5, 0, 4000), 0.0));
}

TEST(SelfMapKeyframeTest, PointsBeyondTheDescriptorRadiusDoNotCount)
{
  SelfMapBuilder b(smallParams());
  // 4000 points on a circle of radius 20 m (> max_radius 15): the query is empty.
  EXPECT_FALSE(b.addScan({0.0, 0.0, 0.0}, ringScan(0, 0, 4000, 20.0), 0.0));
  EXPECT_EQ(b.stats().rejected_few_points, 1U);
}

TEST(SelfMapKeyframeTest, MaxKeyframesStopsGrowth)
{
  SelfMapParams p = smallParams();
  p.max_keyframes = 3;
  SelfMapBuilder b(p);
  for (int i = 0; i < 3; ++i) {
    EXPECT_TRUE(b.addScan({2.0 * i, 0.0, 0.0}, ringScan(2.0 * i, 0, 4000), 0.0));
  }
  const auto snap = b.snapshot();
  const std::size_t points = b.pointCount();
  for (int i = 3; i < 8; ++i) {
    EXPECT_FALSE(b.addScan({2.0 * i, 0.0, 0.0}, ringScan(2.0 * i, 0, 4000), 0.0));
  }
  EXPECT_EQ(b.keyframeCount(), 3U);
  EXPECT_EQ(b.pointCount(), points);
  EXPECT_EQ(b.version(), 3U);
  EXPECT_EQ(b.stats().rejected_max_keyframes, 5U);
  EXPECT_EQ(b.snapshot().get(), snap.get());
}

TEST(SelfMapKeyframeTest, NonFinitePoseOrHeightIsRejected)
{
  SelfMapBuilder b(smallParams());
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(b.addScan({nan, 0.0, 0.0}, ringScan(0, 0, 4000), 0.0));
  EXPECT_FALSE(b.addScan({0.0, 0.0, nan}, ringScan(0, 0, 4000), 0.0));
  EXPECT_FALSE(b.addScan({0.0, 0.0, 0.0}, ringScan(0, 0, 4000), nan));
  EXPECT_EQ(b.stats().rejected_invalid, 3U);
  EXPECT_EQ(b.keyframeCount(), 0U);
  // Non-finite points are skipped, the rest is used.
  Cloud scan = ringScan(0, 0, 4000);
  scan.emplace_back(nan, 0.0F, 0.0F);
  scan.emplace_back(0.0F, std::numeric_limits<float>::infinity(), 1.0F);
  EXPECT_TRUE(b.addScan({0.0, 0.0, 0.0}, scan, 0.0));
  const auto snap = b.snapshot();
  for (const auto & p : snap->map_points) {
    EXPECT_TRUE(p.allFinite());
  }
}

TEST(SelfMapKeyframeTest, KeyframeIdsAndPositionsAreMapFrame)
{
  SelfMapBuilder b(smallParams());
  ASSERT_TRUE(b.addScan({3.0, -2.0, 1.0}, ringScan(3, -2, 4000), 0.0));
  ASSERT_TRUE(b.addScan({5.0, -2.0, 1.0}, ringScan(5, -2, 4000), 0.0));
  const auto snap = b.snapshot();
  ASSERT_EQ(snap->bundle.keyframes.size(), 2U);
  EXPECT_EQ(snap->bundle.keyframes[0].id, 0);
  EXPECT_EQ(snap->bundle.keyframes[1].id, 1);
  EXPECT_EQ(snap->bundle.keyframes[1].xy, Eigen::Vector2d(5.0, -2.0));
  b.reset();
  ASSERT_TRUE(b.addScan({9.0, 9.0, 0.0}, ringScan(9, 9, 4000), 0.0));
  EXPECT_EQ(b.snapshot()->bundle.keyframes[0].id, 0);
}

// ---------------------------------------------------------------- voxel merge

SelfMapParams mergeParams(double voxel, int max_points)
{
  SelfMapParams p;
  p.min_keyframe_points = 1;
  p.map_voxel_m = voxel;
  p.max_map_points = max_points;
  return p;
}

// Nearest map point to `target` (3D).
Eigen::Vector3f nearest(const Cloud & points, const Eigen::Vector3f & target)
{
  Eigen::Vector3f best = points.front();
  for (const auto & p : points) {
    if ((p - target).norm() < (best - target).norm()) {
      best = p;
    }
  }
  return best;
}

TEST(SelfMapMergeTest, VoxelCentroidIsTheMeanOfAllPointsOfTheVoxel)
{
  SelfMapBuilder b(mergeParams(1.0, 1000));
  // Voxel [2,3) x [4,5) x [0,1): three points over two keyframes; voxel
  // [-1,0)^2 x [0,1) checks negative coordinates (floor, not truncation).
  ASSERT_TRUE(b.addScan(
      {0.0, 0.0, 0.0},
      Cloud{{2.2F, 4.2F, 0.2F}, {2.4F, 4.6F, 0.6F}, {-0.2F, -0.2F, 0.5F}, {-0.8F, -0.8F, 0.5F}},
      0.0));
  ASSERT_TRUE(b.addScan({3.0, 0.0, 0.0}, Cloud{{2.9F, 4.4F, 0.4F}, {9.5F, 9.5F, 9.5F}}, 0.0));
  const auto snap = b.snapshot();
  EXPECT_EQ(snap->map_points.size(), 3U);
  EXPECT_EQ(b.pointCount(), 3U);
  const Eigen::Vector3f a = nearest(snap->map_points, {2.5F, 4.4F, 0.4F});
  EXPECT_NEAR((a - Eigen::Vector3f(2.5F, 4.4F, 0.4F)).norm(), 0.0F, 1e-5F);
  const Eigen::Vector3f n = nearest(snap->map_points, {-0.5F, -0.5F, 0.5F});
  EXPECT_NEAR((n - Eigen::Vector3f(-0.5F, -0.5F, 0.5F)).norm(), 0.0F, 1e-5F);
  const Eigen::Vector3f far = nearest(snap->map_points, {9.5F, 9.5F, 9.5F});
  EXPECT_NEAR((far - Eigen::Vector3f(9.5F, 9.5F, 9.5F)).norm(), 0.0F, 1e-5F);
}

TEST(SelfMapMergeTest, CapIsNeverExceededAndDroppedVoxelsAreCounted)
{
  SelfMapBuilder b(mergeParams(1.0, 5));
  // Eight distinct voxels in the first keyframe: five are kept, three dropped.
  Cloud scan;
  for (int i = 0; i < 8; ++i) {
    scan.emplace_back(static_cast<float>(i) + 0.25F, 0.5F, 0.5F);
  }
  ASSERT_TRUE(b.addScan({0.0, 0.0, 0.0}, scan, 0.0));
  EXPECT_EQ(b.pointCount(), 5U);
  EXPECT_EQ(b.stats().dropped_voxels, 3U);
  // The same voxels again: the kept ones refine their centroid, the others are
  // refused again (and counted again).
  Cloud again;
  for (int i = 0; i < 8; ++i) {
    again.emplace_back(static_cast<float>(i) + 0.75F, 0.5F, 0.5F);
  }
  ASSERT_TRUE(b.addScan({2.0, 0.0, 0.0}, again, 0.0));
  EXPECT_EQ(b.pointCount(), 5U);
  EXPECT_EQ(b.stats().dropped_voxels, 6U);
  const auto snap = b.snapshot();
  ASSERT_EQ(snap->map_points.size(), 5U);
  EXPECT_EQ(snap->dropped_voxels, 6U);
  for (int i = 0; i < 5; ++i) {
    const Eigen::Vector3f n = nearest(snap->map_points, {static_cast<float>(i) + 0.5F, 0.5F, 0.5F});
    EXPECT_NEAR((n - Eigen::Vector3f(static_cast<float>(i) + 0.5F, 0.5F, 0.5F)).norm(), 0.0F, 1e-5F)
      << "voxel " << i;
  }
  // The dropped ones are not in the map.
  for (const auto & p : snap->map_points) {
    EXPECT_LT(p.x(), 5.0F);
  }
}

TEST(SelfMapMergeTest, ManyRandomScansStayWithinTheCap)
{
  constexpr int kCap = 2000;
  SelfMapBuilder b(mergeParams(0.25, kCap));
  std::mt19937 rng(7);
  std::uniform_real_distribution<float> u(-10.0F, 10.0F);
  std::uniform_real_distribution<float> uz(0.0F, 2.0F);
  for (int k = 0; k < 40; ++k) {
    Cloud scan;
    for (int i = 0; i < 1500; ++i) {
      scan.emplace_back(u(rng), u(rng), uz(rng));
    }
    b.addScan({1.5 * k, 0.0, 0.0}, scan, 0.0);
    ASSERT_LE(b.pointCount(), static_cast<std::size_t>(kCap));
  }
  EXPECT_EQ(b.pointCount(), static_cast<std::size_t>(kCap));
  EXPECT_GT(b.stats().dropped_voxels, 0U);
  EXPECT_EQ(b.snapshot()->map_points.size(), static_cast<std::size_t>(kCap));
}

TEST(SelfMapMergeTest, SameWallSeenTwiceKeepsOnePointPerVoxel)
{
  SelfMapBuilder b(mergeParams(0.15, 100000));
  Cloud wall;
  for (float y = 0.0F; y < 10.0F; y += 0.05F) {
    for (float z = 0.2F; z < 1.5F; z += 0.1F) {
      wall.emplace_back(3.0F, y, z);
    }
  }
  ASSERT_TRUE(b.addScan({0.0, 5.0, 0.0}, wall, 0.0));
  const std::size_t once = b.pointCount();
  ASSERT_TRUE(b.addScan({2.0, 5.0, 0.0}, wall, 0.0));
  EXPECT_EQ(b.pointCount(), once);
  EXPECT_EQ(b.stats().dropped_voxels, 0U);
}

// ---------------------------------------------------------------- snapshots

TEST(SelfMapSnapshotTest, EmptyBuilderGivesAnEmptySnapshot)
{
  SelfMapBuilder b(smallParams());
  const auto snap = b.snapshot();
  ASSERT_TRUE(snap);
  EXPECT_EQ(snap->version, 0U);
  EXPECT_EQ(snap->keyframe_count, 0U);
  EXPECT_TRUE(snap->bundle.keyframes.empty());
  EXPECT_TRUE(snap->map_points.empty());
  // The same pointer until something changes.
  EXPECT_EQ(b.snapshot().get(), snap.get());
  b.reset();  // nothing to reset: still the same snapshot
  EXPECT_EQ(b.snapshot().get(), snap.get());
  EXPECT_EQ(b.version(), 0U);
}

TEST(SelfMapSnapshotTest, BundleIsInMemoryValid)
{
  SelfMapParams p = smallParams();
  p.ground_z = -0.06;
  p.sensor_height = 0.5;
  p.scan_context.num_rings = 20;
  p.scan_context.num_sectors = 60;
  p.scan_context.search_ratio = 0.2;
  p.scan_context.ring_blur = 0.1;
  SelfMapBuilder b(p);
  ASSERT_TRUE(b.addScan({0.0, 0.0, 0.0}, ringScan(0, 0, 4000), 0.0));
  ASSERT_TRUE(b.addScan({2.0, 0.0, 0.0}, ringScan(2, 0, 4000), 0.0));
  const auto snap = b.snapshot();
  EXPECT_NO_THROW(validateMapBundle(snap->bundle));
  EXPECT_EQ(snap->bundle.augment_count, 1);
  EXPECT_DOUBLE_EQ(snap->bundle.augment_offset, 0.0);
  EXPECT_TRUE(snap->bundle.map_pcd_path.empty());
  EXPECT_DOUBLE_EQ(snap->bundle.ground_z, -0.06);
  EXPECT_DOUBLE_EQ(snap->bundle.sensor_height, 0.5);
  EXPECT_EQ(snap->bundle.params.num_rings, 20);
  EXPECT_EQ(snap->bundle.params.num_sectors, 60);
  EXPECT_DOUBLE_EQ(snap->bundle.params.search_ratio, 0.2);
  EXPECT_DOUBLE_EQ(snap->bundle.params.ring_blur, 0.1);
  ASSERT_EQ(snap->bundle.keyframes.size(), 2U);
  for (const auto & kf : snap->bundle.keyframes) {
    ASSERT_EQ(kf.descriptors.size(), 1U);
    EXPECT_EQ(kf.descriptors[0].rows(), 20);
    EXPECT_EQ(kf.descriptors[0].cols(), 60);
    EXPECT_GT(kf.descriptors[0].sum(), 0.0F);
  }
  EXPECT_EQ(snap->keyframe_count, 2U);
}

TEST(SelfMapSnapshotTest, CachingVersioningAndImmutability)
{
  SelfMapBuilder b(smallParams());
  ASSERT_TRUE(b.addScan({0.0, 0.0, 0.0}, ringScan(0, 0, 4000), 0.0));
  const auto s1 = b.snapshot();
  EXPECT_EQ(s1->version, 1U);
  EXPECT_EQ(b.snapshot().get(), s1.get());

  // Rejected scans change nothing, the snapshot pointer stays.
  EXPECT_FALSE(b.addScan({0.1, 0.0, 0.0}, ringScan(0, 0, 4000), 0.0));
  EXPECT_FALSE(b.addScan({9.0, 0.0, 0.0}, ringScan(9, 0, 50), 0.0));
  EXPECT_EQ(b.snapshot().get(), s1.get());
  EXPECT_EQ(b.version(), 1U);

  const std::size_t points1 = s1->map_points.size();
  const Cloud points_copy = s1->map_points;
  const Descriptor d1 = s1->bundle.keyframes[0].descriptors[0];

  ASSERT_TRUE(b.addScan({3.0, 0.0, 0.0}, ringScan(3, 0, 4000), 0.0));
  ASSERT_TRUE(b.addScan({6.0, 0.0, 0.0}, ringScan(6, 0, 4000), 0.0));
  const auto s2 = b.snapshot();
  EXPECT_NE(s2.get(), s1.get());
  EXPECT_EQ(s2->version, 3U);
  EXPECT_EQ(s2->keyframe_count, 3U);
  EXPECT_GT(s2->map_points.size(), points1);
  EXPECT_EQ(b.snapshot().get(), s2.get());

  // The old snapshot is untouched.
  EXPECT_EQ(s1->version, 1U);
  EXPECT_EQ(s1->keyframe_count, 1U);
  EXPECT_EQ(s1->bundle.keyframes.size(), 1U);
  ASSERT_EQ(s1->map_points.size(), points1);
  for (std::size_t i = 0; i < points1; ++i) {
    ASSERT_EQ(s1->map_points[i], points_copy[i]);
  }
  EXPECT_EQ(s1->bundle.keyframes[0].descriptors[0], d1);

  // reset(): new empty snapshot with a newer version; s2 still intact.
  b.reset();
  const auto s3 = b.snapshot();
  EXPECT_NE(s3.get(), s2.get());
  EXPECT_GT(s3->version, s2->version);
  EXPECT_TRUE(s3->bundle.keyframes.empty());
  EXPECT_TRUE(s3->map_points.empty());
  EXPECT_EQ(b.keyframeCount(), 0U);
  EXPECT_EQ(b.pointCount(), 0U);
  EXPECT_EQ(s2->keyframe_count, 3U);
  EXPECT_EQ(s2->bundle.keyframes.size(), 3U);
  // The version never goes back.
  ASSERT_TRUE(b.addScan({0.0, 0.0, 0.0}, ringScan(0, 0, 4000), 0.0));
  EXPECT_GT(b.version(), s3->version);
}

TEST(SelfMapSnapshotTest, MapPointsAreDeterministic)
{
  const auto build = [] {
      SelfMapBuilder b(smallParams());
      for (int i = 0; i < 5; ++i) {
        b.addScan({2.0 * i, 0.0, 0.0}, ringScan(2.0 * i, 0, 4000), 0.0);
      }
      return b.snapshot();
    };
  const auto a = build();
  const auto c = build();
  ASSERT_EQ(a->map_points.size(), c->map_points.size());
  for (std::size_t i = 0; i < a->map_points.size(); ++i) {
    ASSERT_EQ(a->map_points[i], c->map_points[i]);
  }
}

// ---------------------------------------------------------------- descriptor

TEST(SelfMapDescriptorTest, MatchesTheNodeQueryOfAYawZeroPose)
{
  SelfMapBuilder b(smallParams());
  const Cloud scan = ringScan(4.0, 3.0, 4000);
  ASSERT_TRUE(b.addScan({4.0, 3.0, 1.2}, scan, 0.0));
  const SelfMapParams p = smallParams();
  const Descriptor expected = makeScanContext(
    buildQueryPoints(
      scan, toIsometry({4.0, 3.0, 0.0}, 0.0), p.scan_context.max_radius, p.query_voxel_m, 0.0),
    p.scan_context);
  EXPECT_EQ(b.snapshot()->bundle.keyframes[0].descriptors[0], expected);
}

TEST(SelfMapDescriptorTest, QueryFromTheSameSpotRecoversPositionAndYaw)
{
  SelfMapParams p = smallParams();
  SelfMapBuilder b(p);
  // Asymmetric scene: three walls at different ranges and heights.
  Cloud scene;
  for (float t = -5.0F; t <= 5.0F; t += 0.05F) {
    for (float z = 0.2F; z <= 1.0F; z += 0.1F) {
      scene.emplace_back(6.0F, t, z);
      scene.emplace_back(t, 3.0F, z + 0.5F);
    }
  }
  for (float t = 0.0F; t <= 3.0F; t += 0.05F) {
    for (float z = 0.2F; z <= 2.0F; z += 0.1F) {
      scene.emplace_back(-4.0F, 1.0F + t, z);
    }
  }
  ASSERT_TRUE(b.addScan({0.0, 0.0, 0.7}, scene, 0.0));
  const auto snap = b.snapshot();
  const double yaw = 1.0;
  const Descriptor q = makeScanContext(
    buildQueryPoints(
      scene, toIsometry({0.0, 0.0, yaw}, 0.0), p.scan_context.max_radius, p.query_voxel_m, 0.0),
    p.scan_context);
  const auto result = searchCandidates(snap->bundle, q, SearchParams{}, std::nullopt);
  ASSERT_FALSE(result.empty());
  // (1.0 rad is not a multiple of the 4 degree sector width: ~0.3 sector of
  // discretisation error.)
  EXPECT_LT(result.front().distance, 0.2);
  // The keyframe was added with a robot yaw of 0.7: the seed is still the yaw
  // of the QUERY (descriptors are yaw-0 map-frame scans).
  EXPECT_NEAR(wrapAngle(result.front().yaw_seed - yaw), 0.0, sectorWidth(90));
}

TEST(SelfMapDescriptorTest, HeightsAreRelativeToTheBaseAndOffset)
{
  // Floor at z = 0, base 0.1 m above it ...
  SelfMapParams a = smallParams();
  a.height_offset = 0.1;
  a.ground_z = 0.0;
  SelfMapBuilder ba(a);
  const Cloud scan = ringScan(0, 0, 4000);
  ASSERT_TRUE(ba.addScan({0.0, 0.0, 0.0}, scan, 0.1));
  // ... equals the same scene lifted by 1 m (floor at 1, base at 1.1).
  SelfMapParams l = a;
  l.ground_z = 1.0;
  SelfMapBuilder bl(l);
  Cloud lifted = scan;
  for (auto & pt : lifted) {
    pt.z() += 1.0F;
  }
  ASSERT_TRUE(bl.addScan({0.0, 0.0, 0.0}, lifted, 1.1));
  const Descriptor da = ba.snapshot()->bundle.keyframes[0].descriptors[0];
  const Descriptor dl = bl.snapshot()->bundle.keyframes[0].descriptors[0];
  EXPECT_LT((da - dl).cwiseAbs().maxCoeff(), 1e-4F);
  EXPECT_DOUBLE_EQ(bl.snapshot()->bundle.ground_z, 1.0);
  // Without the offset the same base height shifts every descriptor value down.
  SelfMapParams z = a;
  z.height_offset = 0.0;
  SelfMapBuilder bz(z);
  ASSERT_TRUE(bz.addScan({0.0, 0.0, 0.0}, scan, 0.1));
  const Descriptor dz = bz.snapshot()->bundle.keyframes[0].descriptors[0];
  EXPECT_GT((da - dz).cwiseAbs().maxCoeff(), 0.05F);
}

// ---------------------------------------------------------------- performance

TEST(SelfMapPerformanceTest, SixHundredKeyframesAndA200kPointSnapshot)
{
  constexpr int kScans = 600;
  constexpr int kPointsPerScan = 1500;
  std::mt19937 rng(99);
  std::uniform_real_distribution<float> u(-14.0F, 14.0F);
  std::uniform_real_distribution<float> uz(0.2F, 2.0F);
  std::vector<Cloud> scans(kScans);
  for (int k = 0; k < kScans; ++k) {
    scans[k].reserve(kPointsPerScan);
    for (int i = 0; i < kPointsPerScan; ++i) {
      scans[k].emplace_back(
        static_cast<float>(1.2 * k) + u(rng), u(rng), uz(rng));
    }
  }
  SelfMapBuilder b(SelfMapParams{});
  const auto t0 = std::chrono::steady_clock::now();
  int added = 0;
  for (int k = 0; k < kScans; ++k) {
    added += b.addScan({1.2 * k, 0.0, 0.0}, scans[k], 0.0) ? 1 : 0;
  }
  const double add_seconds = secondsSince(t0);
  EXPECT_EQ(added, kScans);
  EXPECT_EQ(b.keyframeCount(), static_cast<std::size_t>(kScans));
  EXPECT_EQ(b.pointCount(), 200000U);  // 900k random voxels: the cap is hit
  EXPECT_GT(b.stats().dropped_voxels, 0U);

  const auto t1 = std::chrono::steady_clock::now();
  const auto snap = b.snapshot();
  const double snapshot_seconds = secondsSince(t1);
  const auto t2 = std::chrono::steady_clock::now();
  const auto again = b.snapshot();
  const double cached_seconds = secondsSince(t2);
  std::cout << "[ INFO ] " << kScans << " keyframes x " << kPointsPerScan
            << " points: addScan total " << add_seconds << " s (" << 1e3 * add_seconds / kScans
            << " ms each), snapshot of " << snap->map_points.size() << " points / "
            << snap->keyframe_count << " keyframes " << 1e3 * snapshot_seconds
            << " ms, cached snapshot " << 1e6 * cached_seconds << " us" << std::endl;
  EXPECT_EQ(snap->map_points.size(), 200000U);
  EXPECT_EQ(again.get(), snap.get());
  EXPECT_LT(add_seconds, 30.0);
  EXPECT_LT(snapshot_seconds, 0.5);
  EXPECT_LT(cached_seconds, 0.01);
}

// ---------------------------------------------------------------- synthetic arena

void addSegment(
  Cloud & cloud, const Eigen::Vector2f & a, const Eigen::Vector2f & b, float z0, float z1,
  float spacing = 0.1F)
{
  const int n = std::max(1, static_cast<int>((b - a).norm() / spacing));
  const int m = std::max(1, static_cast<int>((z1 - z0) / spacing));
  for (int i = 0; i <= n; ++i) {
    const Eigen::Vector2f p = a + (b - a) * (static_cast<float>(i) / static_cast<float>(n));
    for (int j = 0; j <= m; ++j) {
      cloud.emplace_back(p.x(), p.y(), z0 + (z1 - z0) * static_cast<float>(j) / static_cast<float>(m));
    }
  }
}

void carveFloor(Cloud & cloud, float x0, float y0, float x1, float y1)
{
  cloud.erase(
    std::remove_if(
      cloud.begin(), cloud.end(), [&](const Eigen::Vector3f & p) {
        return p.z() == 0.0F && p.x() >= x0 && p.x() <= x1 && p.y() >= y0 && p.y() <= y1;
      }),
    cloud.end());
}

void addBox(Cloud & cloud, float cx, float cy, float w, float d, float h)
{
  carveFloor(cloud, cx - 0.5F * w, cy - 0.5F * d, cx + 0.5F * w, cy + 0.5F * d);
  const float x0 = cx - 0.5F * w;
  const float x1 = cx + 0.5F * w;
  const float y0 = cy - 0.5F * d;
  const float y1 = cy + 0.5F * d;
  addSegment(cloud, {x0, y0}, {x1, y0}, 0.0F, h);
  addSegment(cloud, {x1, y0}, {x1, y1}, 0.0F, h);
  addSegment(cloud, {x1, y1}, {x0, y1}, 0.0F, h);
  addSegment(cloud, {x0, y1}, {x0, y0}, 0.0F, h);
  for (float x = x0; x <= x1; x += 0.1F) {
    for (float y = y0; y <= y1; y += 0.1F) {
      cloud.emplace_back(x, y, h);
    }
  }
}

void addFloor(Cloud & cloud, float x0, float y0, float x1, float y1)
{
  for (float x = x0; x <= x1; x += 0.2F) {
    for (float y = y0; y <= y1; y += 0.2F) {
      cloud.emplace_back(x, y, 0.0F);
    }
  }
}

void addRoomShell(Cloud & cloud, float x0, float y0, float x1, float y1, float height)
{
  addSegment(cloud, {x0, y0}, {x1, y0}, 0.0F, height);
  addSegment(cloud, {x1, y0}, {x1, y1}, 0.0F, height);
  addSegment(cloud, {x1, y1}, {x0, y1}, 0.0F, height);
  addSegment(cloud, {x0, y1}, {x0, y0}, 0.0F, height);
}

// 28 x 15 m arena with boxes and an L shaped wall; no symmetry (same as
// test_descriptor_search.cpp).
Cloud makeArena()
{
  Cloud c;
  addFloor(c, 0.0F, 0.0F, 28.0F, 15.0F);
  addRoomShell(c, 0.0F, 0.0F, 28.0F, 15.0F, 2.0F);
  addBox(c, 5.0F, 4.0F, 1.5F, 1.5F, 1.0F);
  addBox(c, 11.0F, 10.5F, 2.5F, 1.0F, 0.6F);
  addBox(c, 14.0F, 3.0F, 1.0F, 2.5F, 1.4F);
  addBox(c, 24.5F, 11.0F, 1.8F, 1.8F, 1.2F);
  addBox(c, 8.0F, 7.5F, 0.8F, 0.8F, 1.8F);
  addSegment(c, {18.0F, 0.0F}, {18.0F, 7.0F}, 0.0F, 1.5F);
  addSegment(c, {18.0F, 7.0F}, {22.5F, 7.0F}, 0.0F, 1.5F);
  return c;
}

bool isFreeSpot(const ScanCloud & cloud, const Eigen::Vector2d & pos)
{
  return cloud.countInRadius(pos, 0.5, 0.1, 2.5) == 0U &&
         cloud.countInRadius(pos, 0.5, -0.05, 0.05) > 0U;
}

// One simulated lidar scan (360 degrees, occlusion culled) in WORLD
// coordinates with 10 % dropout and 2 cm noise.
Cloud worldScan(
  const ScanCloud & cloud, const VirtualScanParams & params, const Eigen::Vector2d & pos,
  std::mt19937 & rng)
{
  const Cloud rel = generateVirtualScan(cloud, pos, params);
  std::normal_distribution<float> noise(0.0F, 0.02F);
  std::bernoulli_distribution keep(0.9);
  Cloud world;
  world.reserve(rel.size());
  for (const auto & p : rel) {
    if (!keep(rng)) {
      continue;
    }
    world.emplace_back(
      static_cast<float>(pos.x()) + p.x() + noise(rng),
      static_cast<float>(pos.y()) + p.y() + noise(rng), p.z() + noise(rng));
  }
  return world;
}

struct PathScan
{
  Eigen::Vector2d pos;
  double yaw{0.0};
  Cloud world;
};

struct QueryCase
{
  Eigen::Vector2d pos;
  double yaw{0.0};
  Cloud query;  // robot frame, built like the node
  Descriptor descriptor;
};

// 3D grid over the map points for the nearest neighbour inlier check.
class PointGrid
{
public:
  PointGrid(const Cloud & points, double cell)
  : cell_(cell)
  {
    for (const auto & p : points) {
      cells_[key(cellOf(p.x()), cellOf(p.y()), cellOf(p.z()))].push_back(p);
    }
  }

  bool hasNeighbour(const Eigen::Vector3f & q, double radius) const
  {
    const int cx = cellOf(q.x());
    const int cy = cellOf(q.y());
    const int cz = cellOf(q.z());
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = -1; dz <= 1; ++dz) {
          const auto it = cells_.find(key(cx + dx, cy + dy, cz + dz));
          if (it == cells_.end()) {
            continue;
          }
          for (const auto & p : it->second) {
            if ((p - q).norm() <= radius) {
              return true;
            }
          }
        }
      }
    }
    return false;
  }

private:
  int cellOf(double v) const {return static_cast<int>(std::floor(v / cell_));}
  static std::int64_t key(int x, int y, int z)
  {
    return (static_cast<std::int64_t>(x + 4096) << 40) | (static_cast<std::int64_t>(y + 4096) << 20) |
           static_cast<std::int64_t>(z + 4096);
  }
  double cell_;
  std::unordered_map<std::int64_t, Cloud> cells_;
};

// Fraction of the query points (robot frame) that have a map point within
// `radius` when the robot stands at (pos, yaw) (base_link on the floor).
double inlierRatio(
  const PointGrid & grid, const Cloud & query, const Eigen::Vector2d & pos, double yaw,
  double radius = 0.15)
{
  if (query.empty()) {
    return 0.0;
  }
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  std::size_t inliers = 0;
  for (const auto & q : query) {
    const Eigen::Vector3f w(
      static_cast<float>(pos.x() + c * q.x() - s * q.y()),
      static_cast<float>(pos.y() + s * q.x() + c * q.y()), q.z());
    inliers += grid.hasNeighbour(w, radius) ? 1U : 0U;
  }
  return static_cast<double>(inliers) / static_cast<double>(query.size());
}

class ArenaSelfMapTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    raw_ = new Cloud(makeArena());
    scan_cloud_ = new ScanCloud(*raw_, 4.0);
    params_ = new SelfMapParams();
    scan_params_ = new VirtualScanParams();
    scan_params_->scan_context = params_->scan_context;
    scan_params_->sensor_height = 0.66;

    // Path through the free space of the arena, one scan every 0.3 m.
    const std::vector<Eigen::Vector2d> waypoints{
      {1.5, 1.5}, {1.5, 13.5}, {6.5, 13.5}, {6.5, 5.5}, {9.5, 5.5}, {9.5, 1.5}, {12.0, 1.5},
      {12.0, 8.5}, {16.0, 8.5}, {16.0, 13.5}, {20.0, 13.5}, {20.0, 9.0}, {26.5, 9.0},
      {26.5, 1.5}, {20.0, 1.5}, {20.0, 5.5}, {26.0, 5.5}};
    std::mt19937 rng(20261024);
    path_ = new std::vector<PathScan>();
    non_free_samples_ = 0;
    for (std::size_t i = 0; i + 1 < waypoints.size(); ++i) {
      const Eigen::Vector2d a = waypoints[i];
      const Eigen::Vector2d b = waypoints[i + 1];
      const double length = (b - a).norm();
      const double yaw = std::atan2(b.y() - a.y(), b.x() - a.x());
      for (double d = 0.0; d < length - 1e-9; d += 0.3) {
        PathScan s;
        s.pos = a + (b - a) * (d / length);
        s.yaw = yaw;
        non_free_samples_ += isFreeSpot(*scan_cloud_, s.pos) ? 0 : 1;
        s.world = worldScan(*scan_cloud_, *scan_params_, s.pos, rng);
        path_->push_back(std::move(s));
      }
    }

    builder_ = new SelfMapBuilder(*params_);
    const auto t0 = std::chrono::steady_clock::now();
    for (const auto & s : *path_) {
      builder_->addScan({s.pos.x(), s.pos.y(), s.yaw}, s.world, 0.0);
    }
    add_seconds_ = secondsSince(t0);
    snapshot_ = new std::shared_ptr<const SelfMapSnapshot>(builder_->snapshot());

    // Off-path query poses: free spots 1 - 2 m from the nearest keyframe (the
    // case that matters: the robot is somewhere the drive did not pass
    // exactly), and a "near" set 0.2 - 0.7 m from a keyframe.
    queries_ = new std::vector<QueryCase>(makeQueries(1.0, 2.0, kQueries, rng));
    near_queries_ = new std::vector<QueryCase>(makeQueries(0.2, 0.7, kNearQueries, rng));
  }

  static std::vector<QueryCase> makeQueries(
    double min_kf_distance, double max_kf_distance, std::size_t count, std::mt19937 & rng)
  {
    std::vector<QueryCase> queries;
    std::uniform_real_distribution<double> ux(1.0, 27.0);
    std::uniform_real_distribution<double> uy(1.0, 14.0);
    std::uniform_real_distribution<double> uyaw(-kPi, kPi);
    while (queries.size() < count) {
      const Eigen::Vector2d pos(ux(rng), uy(rng));
      if (!isFreeSpot(*scan_cloud_, pos)) {
        continue;
      }
      double nearest_kf = std::numeric_limits<double>::infinity();
      for (const auto & kf : (*snapshot_)->bundle.keyframes) {
        nearest_kf = std::min(nearest_kf, (kf.xy - pos).norm());
      }
      if (nearest_kf < min_kf_distance || nearest_kf > max_kf_distance) {
        continue;
      }
      QueryCase q;
      q.pos = pos;
      q.yaw = uyaw(rng);
      const Cloud world = worldScan(*scan_cloud_, *scan_params_, pos, rng);
      q.query = buildQueryPoints(
        world, toIsometry({pos.x(), pos.y(), q.yaw}, 0.0), params_->scan_context.max_radius,
        params_->query_voxel_m, 0.0);
      q.descriptor = makeScanContext(q.query, params_->scan_context);
      queries.push_back(std::move(q));
    }
    return queries;
  }

  static void TearDownTestSuite()
  {
    delete near_queries_;
    delete queries_;
    delete snapshot_;
    delete builder_;
    delete path_;
    delete scan_params_;
    delete params_;
    delete scan_cloud_;
    delete raw_;
  }

  static constexpr std::size_t kQueries = 150;
  static constexpr std::size_t kNearQueries = 80;
  static Cloud * raw_;
  static ScanCloud * scan_cloud_;
  static SelfMapParams * params_;
  static VirtualScanParams * scan_params_;
  static std::vector<PathScan> * path_;
  static SelfMapBuilder * builder_;
  static std::shared_ptr<const SelfMapSnapshot> * snapshot_;
  static std::vector<QueryCase> * queries_;
  static std::vector<QueryCase> * near_queries_;
  static int non_free_samples_;
  static double add_seconds_;
};

Cloud * ArenaSelfMapTest::raw_ = nullptr;
ScanCloud * ArenaSelfMapTest::scan_cloud_ = nullptr;
SelfMapParams * ArenaSelfMapTest::params_ = nullptr;
VirtualScanParams * ArenaSelfMapTest::scan_params_ = nullptr;
std::vector<PathScan> * ArenaSelfMapTest::path_ = nullptr;
SelfMapBuilder * ArenaSelfMapTest::builder_ = nullptr;
std::shared_ptr<const SelfMapSnapshot> * ArenaSelfMapTest::snapshot_ = nullptr;
std::vector<QueryCase> * ArenaSelfMapTest::queries_ = nullptr;
std::vector<QueryCase> * ArenaSelfMapTest::near_queries_ = nullptr;
int ArenaSelfMapTest::non_free_samples_ = 0;
double ArenaSelfMapTest::add_seconds_ = 0.0;

TEST_F(ArenaSelfMapTest, SelfMapOfTheDriveIsSane)
{
  const auto & snap = **snapshot_;
  std::cout << "[ INFO ] drive: " << path_->size() << " scans -> " << snap.keyframe_count
            << " keyframes, " << snap.map_points.size() << " map points (dropped voxels "
            << snap.dropped_voxels << "), addScan total " << add_seconds_ << " s" << std::endl;
  EXPECT_EQ(non_free_samples_, 0);
  EXPECT_GT(snap.keyframe_count, 60U);
  EXPECT_LE(snap.keyframe_count, static_cast<std::size_t>(params_->max_keyframes));
  EXPECT_EQ(snap.dropped_voxels, 0U);
  EXPECT_NO_THROW(validateMapBundle(snap.bundle));
  // Keyframes are on the driven path (map frame), no more than ~1 m apart in
  // the sense of the criterion (path samples are 0.3 m apart).
  for (const auto & kf : snap.bundle.keyframes) {
    EXPECT_GE(kf.xy.x(), 1.0);
    EXPECT_LE(kf.xy.x(), 27.0);
  }
  // Every map point is a wall / box point of the arena (centroids of noisy
  // points stay close to the surface).
  std::size_t off_surface = 0;
  for (const auto & p : snap.map_points) {
    if (scan_cloud_->countInRadius(Eigen::Vector2d(p.x(), p.y()), 0.2, p.z() - 0.2, p.z() + 0.2) == 0U) {
      ++off_surface;
    }
  }
  EXPECT_LE(off_surface, snap.map_points.size() / 100);
}

// ---------------------------------------------------------------- search on the snapshot

bool isCorrect(
  const Candidate & c, const QueryCase & q, double radius, double yaw_sectors, double sector_width)
{
  return (c.xy - q.pos).norm() <= radius &&
         std::abs(wrapAngle(c.yaw_seed - q.yaw)) <= yaw_sectors * sector_width;
}

TEST_F(ArenaSelfMapTest, OffPathQueriesAreRelocalizedByTheSnapshotBundle)
{
  const MapBundle & bundle = (*snapshot_)->bundle;
  const double width = sectorWidth(bundle.params.num_sectors);
  const SearchParams search;
  int top1_strict = 0;
  int top1 = 0;
  int top15 = 0;
  int top15_strict = 0;
  int position_only = 0;
  int top1_position = 0;
  // Per distance to the nearest keyframe: [1, 1.5) and [1.5, 2].
  int near_total = 0;
  int near_ok = 0;
  int far_total = 0;
  int far_ok = 0;
  for (const auto & q : *queries_) {
    const auto result = searchCandidates(bundle, q.descriptor, search, std::nullopt);
    double nearest_kf = std::numeric_limits<double>::infinity();
    for (const auto & kf : bundle.keyframes) {
      nearest_kf = std::min(nearest_kf, (kf.xy - q.pos).norm());
    }
    const bool ok15 = std::any_of(
      result.begin(), result.end(), [&](const Candidate & c) {return isCorrect(c, q, 2.5, 3.0, width);});
    (nearest_kf < 1.5 ? near_total : far_total) += 1;
    (nearest_kf < 1.5 ? near_ok : far_ok) += ok15 ? 1 : 0;
    top1_position += (result.front().xy - q.pos).norm() <= 2.5 ? 1 : 0;
    ASSERT_FALSE(result.empty());
    ASSERT_LE(result.size(), static_cast<std::size_t>(search.top_k));
    top1_strict += isCorrect(result.front(), q, 2.0, 2.0, width) ? 1 : 0;
    top1 += isCorrect(result.front(), q, 2.5, 3.0, width) ? 1 : 0;
    top15 += std::any_of(
      result.begin(), result.end(), [&](const Candidate & c) {return isCorrect(c, q, 2.5, 3.0, width);}) ? 1 : 0;
    top15_strict += std::any_of(
      result.begin(), result.end(), [&](const Candidate & c) {return isCorrect(c, q, 2.0, 2.0, width);}) ? 1 : 0;
    position_only += std::any_of(
      result.begin(), result.end(), [&](const Candidate & c) {return (c.xy - q.pos).norm() <= 2.5;}) ? 1 : 0;
  }
  const double n = static_cast<double>(queries_->size());
  std::cout << "[ INFO ] " << queries_->size() << " off-path poses (1 - 2 m from the nearest keyframe, "
            << (*snapshot_)->keyframe_count << " keyframes): top-1 (2.5 m, 3 sectors) "
            << 100.0 * top1 / n << " %, top-1 strict (2 m, 2 sectors) " << 100.0 * top1_strict / n
            << " %, top-15 (2.5 m, 3 sectors) " << 100.0 * top15 / n
            << " %, top-15 strict (2 m, 2 sectors) " << 100.0 * top15_strict / n
            << " %, top-15 position only (2.5 m) " << 100.0 * position_only / n
            << " %, top-1 position only " << 100.0 * top1_position / n << " %; top-15 by distance to the nearest keyframe: 1 - 1.5 m "
            << near_ok << " / " << near_total << ", 1.5 - 2 m " << far_ok << " / " << far_total << std::endl;
  // Measured (seed 20261024): top-15 91 % (3 sectors) / 95 % (position only),
  // top-1 about 38 %. The thresholds leave a margin for libm differences. Top-1
  // is weak on purpose of the setup: the query stands 1 - 2 m from the nearest
  // keyframe (one real descriptor each, no augmentation), the node verifies
  // the whole list with GICP and a yaw sweep, so the list is what counts.
  EXPECT_GE(top15 / n, 0.85);
  EXPECT_GE(position_only / n, 0.90);
  EXPECT_GE(top1_position / n, 0.25);  // chance level is about 6 %
}

TEST_F(ArenaSelfMapTest, QueriesNearAKeyframeAreMatchedFirst)
{
  const MapBundle & bundle = (*snapshot_)->bundle;
  const double width = sectorWidth(bundle.params.num_sectors);
  int top1 = 0;
  int top15 = 0;
  for (const auto & q : *near_queries_) {
    const auto result = searchCandidates(bundle, q.descriptor, SearchParams{}, std::nullopt);
    ASSERT_FALSE(result.empty());
    top1 += isCorrect(result.front(), q, 2.0, 2.0, width) ? 1 : 0;
    top15 += std::any_of(
      result.begin(), result.end(), [&](const Candidate & c) {return isCorrect(c, q, 2.0, 2.0, width);}) ? 1 : 0;
  }
  const double n = static_cast<double>(near_queries_->size());
  std::cout << "[ INFO ] " << near_queries_->size()
            << " poses 0.2 - 0.7 m from a keyframe: top-1 (2 m, 2 sectors) " << 100.0 * top1 / n
            << " %, top-15 " << 100.0 * top15 / n << " %" << std::endl;
  EXPECT_GE(top1 / n, 0.95);
  EXPECT_GE(top15 / n, 0.98);
}

TEST_F(ArenaSelfMapTest, PositionPriorAndLocalThenGlobalWorkOnTheSnapshot)
{
  const MapBundle & bundle = (*snapshot_)->bundle;
  const double width = sectorWidth(bundle.params.num_sectors);
  const SearchParams search;
  int global_top1 = 0;
  int local_top1 = 0;
  for (const auto & q : *queries_) {
    PositionPrior prior;
    prior.xy = q.pos + Eigen::Vector2d(1.5, -1.0);
    prior.radius = 4.0;
    const auto global = searchCandidates(bundle, q.descriptor, search, std::nullopt);
    const auto local = searchCandidates(bundle, q.descriptor, search, prior);
    for (const auto & c : local) {
      EXPECT_EQ(c.source, CandidateSource::kLocal);
      EXPECT_LE((c.xy - prior.xy).norm(), prior.radius + 1e-9);
    }
    global_top1 += isCorrect(global.front(), q, 2.5, 3.0, width) ? 1 : 0;
    local_top1 += (!local.empty() && isCorrect(local.front(), q, 2.5, 3.0, width)) ? 1 : 0;

    // Local first, global after: the local list leads, the fallback entries are
    // global and not duplicated.
    const auto both = searchLocalThenGlobal(bundle, q.descriptor, search, prior, 5);
    ASSERT_GE(both.size(), local.size());
    for (std::size_t i = 0; i < local.size(); ++i) {
      EXPECT_EQ(both[i].keyframe_id, local[i].keyframe_id);
    }
    std::vector<int> ids;
    for (const auto & c : both) {
      ids.push_back(c.keyframe_id);
    }
    std::sort(ids.begin(), ids.end());
    EXPECT_TRUE(std::adjacent_find(ids.begin(), ids.end()) == ids.end());

    // A yaw prior gates the seeds.
    prior.yaw = q.yaw;
    prior.yaw_sigma = 0.3;
    for (const auto & c : searchCandidates(bundle, q.descriptor, search, prior)) {
      EXPECT_LE(std::abs(wrapAngle(c.yaw_seed - q.yaw)), std::max(0.9, 2.0 * width) + 1e-9);
    }
  }
  std::cout << "[ INFO ] top-1 correct: global " << global_top1 << " / " << queries_->size()
            << ", with a 4 m prior " << local_top1 << std::endl;
  EXPECT_GE(local_top1, global_top1);
  EXPECT_GE(local_top1, static_cast<int>(0.6 * queries_->size()));

  // A prior with no keyframe nearby: only the global fallback entries remain.
  PositionPrior far;
  far.xy = Eigen::Vector2d(100.0, 100.0);
  far.radius = 3.0;
  const auto fallback =
    searchLocalThenGlobal(bundle, (*queries_)[0].descriptor, search, far, 5);
  const auto global = searchCandidates(bundle, (*queries_)[0].descriptor, search, std::nullopt);
  ASSERT_EQ(fallback.size(), 5U);
  for (std::size_t i = 0; i < fallback.size(); ++i) {
    EXPECT_EQ(fallback[i].source, CandidateSource::kGlobal);
    EXPECT_EQ(fallback[i].keyframe_id, global[i].keyframe_id);
  }
}

TEST_F(ArenaSelfMapTest, QueryAgreesWithTheSnapshotMapAtTheTruePoseNotAtAWrongOne)
{
  const PointGrid grid((*snapshot_)->map_points, 0.15);
  std::mt19937 rng(11);
  std::uniform_real_distribution<double> ua(0.0, 2.0 * kPi);
  std::uniform_real_distribution<double> ud(3.0, 6.0);
  std::uniform_real_distribution<double> uy(0.8, 2.4);
  double sum_true = 0.0;
  double sum_wrong = 0.0;
  double min_true = 1.0;
  double max_wrong = 0.0;
  int better = 0;
  for (const auto & q : *queries_) {
    const double at_truth = inlierRatio(grid, q.query, q.pos, q.yaw);
    const double a = ua(rng);
    const Eigen::Vector2d wrong_pos = q.pos + ud(rng) * Eigen::Vector2d(std::cos(a), std::sin(a));
    const double wrong_yaw = wrapAngle(q.yaw + (rng() % 2 == 0 ? 1.0 : -1.0) * uy(rng));
    const double at_wrong = inlierRatio(grid, q.query, wrong_pos, wrong_yaw);
    sum_true += at_truth;
    sum_wrong += at_wrong;
    min_true = std::min(min_true, at_truth);
    max_wrong = std::max(max_wrong, at_wrong);
    better += at_truth > at_wrong ? 1 : 0;
  }
  const double n = static_cast<double>(queries_->size());
  std::cout << "[ INFO ] nearest-neighbour inlier ratio (0.15 m): true pose mean " << sum_true / n
            << " (min " << min_true << "), wrong pose mean " << sum_wrong / n << " (max "
            << max_wrong << "), true better in " << better << " / " << queries_->size() << std::endl;
  EXPECT_GE(sum_true / n, 0.95);
  EXPECT_GE(min_true, 0.8);
  EXPECT_LE(sum_wrong / n, 0.15);
  EXPECT_GE(better, static_cast<int>(0.98 * n));
}

// ---------------------------------------------------------------- frame change

// Thickness of the south wall (y = 0) in the merged map [m]: the y extent of
// the map points that belong to it. A second copy of the wall (scans fed in an
// inconsistent frame) shows up as a large value.
double southWallThickness(const Cloud & points)
{
  double lo = std::numeric_limits<double>::infinity();
  double hi = -std::numeric_limits<double>::infinity();
  for (const auto & p : points) {
    // (the L wall starts at the south wall around x = 18)
    if (std::abs(p.y()) < 0.6 && p.x() > 4.0 && p.x() < 24.0 && std::abs(p.x() - 18.0) > 1.0 &&
      p.z() > 0.3 && p.z() < 1.9)
    {
      lo = std::min(lo, static_cast<double>(p.y()));
      hi = std::max(hi, static_cast<double>(p.y()));
    }
  }
  return hi - lo;
}

// Replays the drive with a map->odom change at `split`: the first scans come
// from the odom frame A (identity map->odom), the later ones from a restarted
// LIO whose odom frame B is `odom_b` in the map frame. The caller converts the
// odom data with its estimate of map->odom, which is `odom_b` composed with
// `error` (the registration error of the relocalization). The map frame is the
// world frame, so a zero error gives exactly the same input as no change.
std::shared_ptr<const SelfMapSnapshot> replayWithFrameChange(
  const std::vector<PathScan> & path, std::size_t split, const SelfMapParams & params,
  const Pose2 & odom_b, const Pose2 & error, std::shared_ptr<const SelfMapSnapshot> * at_split)
{
  SelfMapBuilder builder(params);
  const Eigen::Isometry3d map_to_odom_true = toIsometry(odom_b);
  const Eigen::Isometry3d map_to_odom_est = map_to_odom_true * toIsometry(error);
  for (std::size_t i = 0; i < path.size(); ++i) {
    if (i == split && at_split != nullptr) {
      *at_split = builder.snapshot();
    }
    const PathScan & s = path[i];
    Cloud points = s.world;
    Eigen::Isometry3d map_to_odom = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d map_to_odom_used = Eigen::Isometry3d::Identity();
    if (i >= split) {
      map_to_odom = map_to_odom_true;
      map_to_odom_used = map_to_odom_est;
    }
    // world (= true map) -> odom -> map as the caller computes it.
    const Eigen::Isometry3d odom_to_map_used_chain = map_to_odom_used * map_to_odom.inverse();
    for (auto & p : points) {
      p = (odom_to_map_used_chain * p.cast<double>()).cast<float>();
    }
    const Pose2 pose = fromIsometry(
      odom_to_map_used_chain * toIsometry({s.pos.x(), s.pos.y(), s.yaw}));
    builder.addScan(pose, points, 0.0);
  }
  return builder.snapshot();
}

TEST_F(ArenaSelfMapTest, MapStaysConsistentAcrossAMapToOdomChange)
{
  const std::size_t split = path_->size() / 2;
  const Pose2 odom_b{3.0, -2.0, 0.7};
  const auto reference = replayWithFrameChange(*path_, split, *params_, odom_b, {0, 0, 0}, nullptr);
  // The reference equals the plain drive.
  EXPECT_EQ(reference->keyframe_count, (*snapshot_)->keyframe_count);

  std::shared_ptr<const SelfMapSnapshot> before;
  const auto changed = replayWithFrameChange(
    *path_, split, *params_, odom_b, {0.02, -0.01, 0.0017}, &before);
  const auto broken = replayWithFrameChange(
    *path_, split, *params_, odom_b, {0.5, 0.3, 0.05}, nullptr);

  const double t_ref = southWallThickness(reference->map_points);
  const double t_changed = southWallThickness(changed->map_points);
  const double t_broken = southWallThickness(broken->map_points);
  std::cout << "[ INFO ] frame change after scan " << split << " of " << path_->size()
            << ": map points reference " << reference->map_points.size() << ", consistent change "
            << changed->map_points.size() << " (2 cm / 0.1 deg error), inconsistent feed "
            << broken->map_points.size() << " (0.5 m / 3 deg error); south wall thickness "
            << 100.0 * t_ref << " / " << 100.0 * t_changed << " / " << 100.0 * t_broken << " cm"
            << std::endl;

  // Consistent feed: no doubled walls.
  EXPECT_LT(t_ref, 0.08);
  EXPECT_LT(t_changed, 0.15);
  EXPECT_LE(changed->map_points.size(), reference->map_points.size() * 11 / 10);
  EXPECT_EQ(changed->keyframe_count, reference->keyframe_count);
  // The inconsistent feed is what the check would catch.
  EXPECT_GT(t_broken, 0.3);
  EXPECT_GT(broken->map_points.size(), reference->map_points.size() * 11 / 10);

  // Older keyframes keep their map-frame coordinates and descriptors.
  ASSERT_TRUE(before);
  ASSERT_GT(before->bundle.keyframes.size(), 10U);
  ASSERT_LT(before->bundle.keyframes.size(), changed->bundle.keyframes.size());
  for (std::size_t i = 0; i < before->bundle.keyframes.size(); ++i) {
    EXPECT_EQ(before->bundle.keyframes[i].xy, changed->bundle.keyframes[i].xy);
    EXPECT_EQ(before->bundle.keyframes[i].descriptors[0], changed->bundle.keyframes[i].descriptors[0]);
  }

  // The search quality of the changed map matches the plain drive.
  const MapBundle & plain = (*snapshot_)->bundle;
  const double width = sectorWidth(plain.params.num_sectors);
  int plain_ok = 0;
  int changed_ok = 0;
  for (const auto & q : *queries_) {
    const auto a = searchCandidates(plain, q.descriptor, SearchParams{}, std::nullopt);
    const auto b = searchCandidates(changed->bundle, q.descriptor, SearchParams{}, std::nullopt);
    plain_ok += std::any_of(
      a.begin(), a.end(), [&](const Candidate & c) {return isCorrect(c, q, 2.5, 3.0, width);}) ? 1 : 0;
    changed_ok += std::any_of(
      b.begin(), b.end(), [&](const Candidate & c) {return isCorrect(c, q, 2.5, 3.0, width);}) ? 1 : 0;
  }
  std::cout << "[ INFO ] top-15 after the change " << changed_ok << " / " << queries_->size()
            << " (plain drive " << plain_ok << ")" << std::endl;
  EXPECT_GE(changed_ok, plain_ok - static_cast<int>(queries_->size() / 20));
}

}  // namespace
}  // namespace small_gicp_relocalization
