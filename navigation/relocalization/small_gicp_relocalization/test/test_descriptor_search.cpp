// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <optional>
#include <random>
#include <set>
#include <vector>

#include <gtest/gtest.h>

#include "small_gicp_relocalization/bundle_builder.hpp"
#include "small_gicp_relocalization/descriptor_search.hpp"
#include "small_gicp_relocalization/pose2.hpp"

namespace small_gicp_relocalization
{
namespace
{

using Cloud = std::vector<Eigen::Vector3f>;

// ---------------------------------------------------------------- synthetic maps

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

// Removes floor points (z == 0) inside the rectangle: a real map has no floor
// under objects.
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

// 28 x 15 m arena with boxes and an L shaped wall; no symmetry.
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
  addSegment(c, {18.0F, 0.0F}, {18.0F, 7.0F}, 0.0F, 1.5F);   // L wall: long leg
  addSegment(c, {18.0F, 7.0F}, {22.5F, 7.0F}, 0.0F, 1.5F);   // short leg
  return c;
}

// Two identical closed rooms side by side (translation copy), each with an
// asymmetric layout. Room A: x in [0, 12], room B: x in [14, 26].
constexpr float kRoomShift = 14.0F;
Cloud makeTwinRooms()
{
  Cloud c;
  for (const float dx : {0.0F, kRoomShift}) {
    addFloor(c, dx, 0.0F, dx + 12.0F, 10.0F);
    addRoomShell(c, dx, 0.0F, dx + 12.0F, 10.0F, 2.0F);
    addBox(c, dx + 3.0F, 3.0F, 1.5F, 1.5F, 1.0F);
    addBox(c, dx + 8.5F, 7.0F, 2.0F, 1.0F, 1.4F);
    addSegment(c, {dx + 6.0F, 0.0F}, {dx + 6.0F, 4.5F}, 0.0F, 1.5F);
  }
  return c;
}

BundleBuildParams buildParams()
{
  BundleBuildParams p;
  p.ground_z = 0.0;
  return p;
}

MapBundle buildBundle(const Cloud & raw, const BundleBuildParams & params, BundleBuildStats * stats)
{
  return generateBundleFromCloud(voxelDownsampleCentroid(raw, 0.15), params, stats);
}

// Query descriptor of a robot at (x, y, yaw): the yaw-0 map-frame scan rotated
// into the robot frame, with 10 % dropout and 2 cm noise.
Descriptor queryDescriptor(
  const ScanCloud & cloud, const VirtualScanParams & scan_params, const Eigen::Vector2d & pos,
  double yaw, std::mt19937 & rng)
{
  const Cloud scan = generateVirtualScan(cloud, pos, scan_params);
  std::normal_distribution<float> noise(0.0F, 0.02F);
  std::bernoulli_distribution keep(0.9);
  const float c = static_cast<float>(std::cos(-yaw));
  const float s = static_cast<float>(std::sin(-yaw));
  Cloud robot;
  robot.reserve(scan.size());
  for (const auto & p : scan) {
    if (!keep(rng)) {
      continue;
    }
    robot.emplace_back(
      c * p.x() - s * p.y() + noise(rng), s * p.x() + c * p.y() + noise(rng), p.z() + noise(rng));
  }
  return makeScanContext(robot, scan_params.scan_context);
}

// A spot a robot could stand on: floor nearby, no wall / box (any height up
// to 2.5 m, tops included) within 0.5 m.
bool isFreeSpot(const ScanCloud & cloud, const Eigen::Vector2d & pos)
{
  return cloud.countInRadius(pos, 0.5, 0.1, 2.5) == 0U &&
         cloud.countInRadius(pos, 0.5, -0.05, 0.05) > 0U;
}

bool isCorrect(
  const Candidate & c, const Eigen::Vector2d & pos, double yaw, double sector_width,
  double yaw_sectors = 2.0)
{
  return (c.xy - pos).norm() <= 2.0 &&
         std::abs(wrapAngle(c.yaw_seed - yaw)) <= yaw_sectors * sector_width;
}

// ---------------------------------------------------------------- arena tests

class ArenaSearchTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    raw_ = new Cloud(makeArena());
    stats_ = new BundleBuildStats();
    const auto t0 = std::chrono::steady_clock::now();
    bundle_ = new MapBundle(buildBundle(*raw_, buildParams(), stats_));
    build_seconds_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    scan_cloud_ = new ScanCloud(*raw_, 4.0);
  }
  static void TearDownTestSuite()
  {
    delete scan_cloud_;
    delete bundle_;
    delete stats_;
    delete raw_;
  }

  static Cloud * raw_;
  static BundleBuildStats * stats_;
  static MapBundle * bundle_;
  static ScanCloud * scan_cloud_;
  static double build_seconds_;
};

Cloud * ArenaSearchTest::raw_ = nullptr;
BundleBuildStats * ArenaSearchTest::stats_ = nullptr;
MapBundle * ArenaSearchTest::bundle_ = nullptr;
ScanCloud * ArenaSearchTest::scan_cloud_ = nullptr;
double ArenaSearchTest::build_seconds_ = 0.0;

TEST_F(ArenaSearchTest, BundleGenerationIsSane)
{
  std::cout << "[ INFO ] arena bundle: " << stats_->keyframes << " keyframes of "
            << stats_->grid_positions << " grid positions (no ground " << stats_->rejected_no_ground
            << ", obstacle " << stats_->rejected_obstacle << "), " << stats_->augment_fallbacks
            << " augment fallbacks, descriptors " << stats_->descriptor_seconds << " s, total "
            << build_seconds_ << " s" << std::endl;
  EXPECT_FALSE(stats_->ground_z_estimated);
  EXPECT_GT(stats_->keyframes, 100U);
  EXPECT_GT(stats_->rejected_obstacle, 0U);
  ASSERT_EQ(bundle_->augment_count, 3);
  for (const auto & kf : bundle_->keyframes) {
    EXPECT_EQ(kf.descriptors.size(), 3U);
    EXPECT_GE(kf.xy.x(), 0.0);
    EXPECT_LE(kf.xy.x(), 28.0);
    // No keyframe inside a box.
    EXPECT_EQ(scan_cloud_->countInRadius(kf.xy, 0.3, 0.1, 0.8), 0U);
  }
  EXPECT_NO_THROW(validateMapBundle(*bundle_));
}

TEST_F(ArenaSearchTest, GroundIsEstimatedWhenNotGiven)
{
  Cloud shifted = *raw_;
  for (auto & p : shifted) {
    p.z() -= 0.66F;
  }
  EXPECT_NEAR(estimateGroundZ(voxelDownsampleCentroid(shifted, 0.15)), -0.66, 0.05);
}

TEST_F(ArenaSearchTest, RandomPosesAreRelocalizedByDescriptorSearch)
{
  constexpr double kPi = 3.14159265358979323846;
  constexpr int kTrials = 300;
  const double width = sectorWidth(bundle_->params.num_sectors);
  VirtualScanParams scan_params;
  scan_params.scan_context = bundle_->params;
  scan_params.sensor_height = bundle_->sensor_height;

  std::mt19937 rng(20261023);
  std::uniform_real_distribution<double> ux(1.0, 27.0);
  std::uniform_real_distribution<double> uy(1.0, 14.0);
  std::uniform_real_distribution<double> uyaw(-kPi, kPi);

  int trials = 0;
  int top1_ok = 0;
  int top1_pos_ok = 0;
  int top15_ok = 0;
  int top15_ok_3 = 0;
  int top15_pos_ok = 0;
  int local_top1_ok = 0;
  SearchParams params;
  while (trials < kTrials) {
    const Eigen::Vector2d pos(ux(rng), uy(rng));
    if (!isFreeSpot(*scan_cloud_, pos)) {
      continue;  // inside / next to an obstacle
    }
    const double yaw = uyaw(rng);
    ++trials;
    const Descriptor q = queryDescriptor(*scan_cloud_, scan_params, pos, yaw, rng);
    const auto result = searchCandidates(*bundle_, q, params, std::nullopt);
    ASSERT_FALSE(result.empty());
    top1_pos_ok += (result.front().xy - pos).norm() <= 2.0 ? 1 : 0;
    top1_ok += isCorrect(result.front(), pos, yaw, width) ? 1 : 0;
    const bool any_correct = std::any_of(result.begin(), result.end(), [&](const Candidate & c) {
        return isCorrect(c, pos, yaw, width);
      });
    top15_ok += any_correct ? 1 : 0;
    top15_ok_3 += std::any_of(result.begin(), result.end(), [&](const Candidate & c) {
        return isCorrect(c, pos, yaw, width, 3.0);
      }) ? 1 : 0;
    top15_pos_ok += std::any_of(result.begin(), result.end(), [&](const Candidate & c) {
        return (c.xy - pos).norm() <= 2.0;
      }) ? 1 : 0;
    if (!any_correct) {
      std::cout << "[ MISS ] pos " << pos.transpose() << " yaw " << yaw << ":";
      for (std::size_t i = 0; i < std::min<std::size_t>(result.size(), 4U); ++i) {
        std::cout << "  (" << result[i].xy.transpose() << " yaw " << result[i].yaw_seed << " d "
                  << result[i].distance << ")";
      }
      std::cout << std::endl;
    }

    // With a 4 m position prior the local search must do at least as well.
    PositionPrior prior;
    prior.xy = pos + Eigen::Vector2d(1.5, -1.0);
    prior.radius = 4.0;
    const auto local = searchCandidates(*bundle_, q, params, prior);
    if (!local.empty() && isCorrect(local.front(), pos, yaw, width)) {
      ++local_top1_ok;
    }
  }
  const double top1_rate = static_cast<double>(top1_ok) / trials;
  const double top15_rate = static_cast<double>(top15_ok) / trials;
  std::cout << "[ INFO ] " << trials << " random poses: top-1 position within 2 m "
            << 100.0 * top1_pos_ok / trials << " %, top-1 position and yaw (2 sectors) "
            << 100.0 * top1_rate << " %, top-15 contains a correct one " << 100.0 * top15_rate
            << " % (yaw tolerance 3 sectors: " << 100.0 * top15_ok_3 / trials
            << " %, position only: " << 100.0 * top15_pos_ok / trials << " %), local search (4 m prior) top-1 " << 100.0 * local_top1_ok / trials << " %"
            << std::endl;
  EXPECT_GE(top1_rate, 0.90);
  // A candidate up to 2 m away has a yaw seed that is only good to a few
  // sectors (parallax of near walls; the remaining misses stand 0.6 m from
  // the L wall where the nearest keyframe is >1 m away), so the strict
  // 2-sector figure is reported and bounded, not forced to 100 %.
  EXPECT_GE(top15_rate, 0.98);
  EXPECT_GE(top15_ok_3, trials * 99 / 100);
  EXPECT_EQ(top15_pos_ok, trials);
  EXPECT_GE(static_cast<double>(local_top1_ok) / trials, top1_rate - 1e-9);
}

TEST_F(ArenaSearchTest, SearchIsDeterministicAndSorted)
{
  VirtualScanParams scan_params;
  scan_params.scan_context = bundle_->params;
  scan_params.sensor_height = bundle_->sensor_height;
  std::mt19937 rng(5);
  const Descriptor q = queryDescriptor(*scan_cloud_, scan_params, {20.3, 11.7}, 0.4, rng);
  SearchParams params;
  const auto a = searchCandidates(*bundle_, q, params, std::nullopt);
  const auto b = searchCandidates(*bundle_, q, params, std::nullopt);
  ASSERT_EQ(a.size(), b.size());
  ASSERT_LE(a.size(), static_cast<std::size_t>(params.top_k));
  std::set<int> ids;
  for (std::size_t i = 0; i < a.size(); ++i) {
    EXPECT_EQ(a[i].keyframe_id, b[i].keyframe_id);
    EXPECT_EQ(a[i].distance, b[i].distance);
    EXPECT_EQ(a[i].yaw_seed, b[i].yaw_seed);
    EXPECT_TRUE(ids.insert(a[i].keyframe_id).second) << "one candidate per keyframe";
    if (i > 0) {
      EXPECT_LE(a[i - 1].distance, a[i].distance);
    }
    EXPECT_EQ(a[i].source, CandidateSource::kGlobal);
  }
}

// ---------------------------------------------------------------- twin rooms

TEST(TwinRoomSearch, PriorSelectsTheTrueHalf)
{
  constexpr double kPi = 3.14159265358979323846;
  const Cloud raw = makeTwinRooms();
  BundleBuildStats stats;
  const MapBundle bundle = buildBundle(raw, buildParams(), &stats);
  const ScanCloud scan_cloud(raw, 4.0);
  VirtualScanParams scan_params;
  scan_params.scan_context = bundle.params;
  scan_params.sensor_height = bundle.sensor_height;

  std::mt19937 rng(77);
  std::uniform_real_distribution<double> ux(1.0, 11.0);
  std::uniform_real_distribution<double> uy(1.0, 9.0);
  std::uniform_real_distribution<double> uyaw(-kPi, kPi);

  int trials = 0;
  int both_halves = 0;
  int prior_ok = 0;
  int top1_in_true_half_with_prior = 0;
  SearchParams params;
  params.top_k = 30;
  while (trials < 40) {
    const Eigen::Vector2d pos(ux(rng), uy(rng));
    if (!isFreeSpot(scan_cloud, pos)) {
      continue;
    }
    ++trials;
    const Descriptor q = queryDescriptor(scan_cloud, scan_params, pos, uyaw(rng), rng);
    const auto global = searchCandidates(bundle, q, params, std::nullopt);
    bool in_a = false;
    bool in_b = false;
    for (const auto & c : global) {
      const double kx = bundle.keyframes[static_cast<std::size_t>(c.keyframe_id)].xy.x();
      in_a = in_a || kx < 12.0;
      in_b = in_b || kx > kRoomShift;
    }
    both_halves += (in_a && in_b) ? 1 : 0;

    PositionPrior prior;
    prior.xy = pos + Eigen::Vector2d(0.5, 0.5);
    prior.radius = 2.5;
    const auto local = searchCandidates(bundle, q, params, prior);
    bool all_in_a = !local.empty();
    for (const auto & c : local) {
      all_in_a = all_in_a && c.xy.x() <= prior.xy.x() + prior.radius && c.xy.x() < 13.0 &&
        c.source == CandidateSource::kLocal && (c.xy - prior.xy).norm() <= prior.radius + 1e-9;
    }
    prior_ok += all_in_a ? 1 : 0;
    top1_in_true_half_with_prior +=
      (!local.empty() && (local.front().xy - pos).norm() <= 3.0) ? 1 : 0;
  }
  std::cout << "[ INFO ] twin rooms (" << stats.keyframes << " keyframes): " << both_halves << "/"
            << trials << " global top-30 lists contain both halves; " << prior_ok << "/" << trials
            << " prior-filtered lists are entirely in the true half; local top-1 within 3 m "
            << top1_in_true_half_with_prior << "/" << trials << std::endl;
  EXPECT_EQ(both_halves, trials);
  EXPECT_EQ(prior_ok, trials);
  EXPECT_GE(top1_in_true_half_with_prior, trials * 9 / 10);
}

// ---------------------------------------------------------------- hand made bundle

constexpr int kRings = 6;
constexpr int kSectors = 12;

Descriptor randomDescriptor(unsigned seed)
{
  std::mt19937 rng(seed);
  std::uniform_real_distribution<float> val(0.2F, 3.0F);
  std::bernoulli_distribution occupied(0.35);
  Descriptor d = Descriptor::Zero(kRings, kSectors);
  for (Eigen::Index i = 0; i < d.size(); ++i) {
    if (occupied(rng)) {
      d.data()[i] = val(rng);
    }
  }
  return d;
}

// Query column j equals candidate column (j + shift) % S (see scan_context.hpp).
Descriptor shifted(const Descriptor & candidate, int shift)
{
  Descriptor q(candidate.rows(), candidate.cols());
  for (int j = 0; j < candidate.cols(); ++j) {
    q.col(j) = candidate.col((j + shift) % candidate.cols());
  }
  return q;
}

// 12 keyframes along x (3 m apart, 2 augmented descriptors 0.5 m to the side).
MapBundle makeLineBundle()
{
  MapBundle b;
  b.params.num_rings = kRings;
  b.params.num_sectors = kSectors;
  b.params.max_radius = 12.0;
  b.params.search_ratio = 0.5;
  b.augment_count = 2;
  b.augment_offset = 0.5;
  b.ground_z = 0.0;
  b.sensor_height = 0.66;
  for (int i = 0; i < 12; ++i) {
    Keyframe kf;
    kf.id = i;
    kf.xy = Eigen::Vector2d(3.0 * i, 0.0);
    kf.descriptors.push_back(randomDescriptor(100U + static_cast<unsigned>(i)));
    kf.descriptors.push_back(randomDescriptor(200U + static_cast<unsigned>(i)));
    b.keyframes.push_back(kf);
  }
  return b;
}

SearchParams openSearch()
{
  SearchParams p;
  p.distance_threshold = 1.0;
  p.top_k = 50;
  return p;
}

TEST(DescriptorSearch, FindsShiftedKeyframeAndReportsYawConvention)
{
  const MapBundle b = makeLineBundle();
  const double width = sectorWidth(kSectors);
  for (const int shift : {0, 3, 5, 9}) {
    const Descriptor q = shifted(b.keyframes[4].descriptors[0], shift);
    const auto r = searchCandidates(b, q, openSearch(), std::nullopt);
    ASSERT_FALSE(r.empty());
    EXPECT_EQ(r.front().keyframe_id, 4);
    EXPECT_EQ(r.front().augment_index, 0);
    EXPECT_NEAR(r.front().distance, 0.0, 1e-6);
    EXPECT_EQ(r.front().xy, b.keyframes[4].xy);
    EXPECT_NEAR(
      std::abs(wrapAngle(r.front().yaw_seed - shift * width)), 0.0, 1e-9) << "shift " << shift;
  }
}

TEST(DescriptorSearch, AugmentedDescriptorGivesOffsetPosition)
{
  const MapBundle b = makeLineBundle();
  const Descriptor q = b.keyframes[6].descriptors[1];
  const auto r = searchCandidates(b, q, openSearch(), std::nullopt);
  ASSERT_FALSE(r.empty());
  EXPECT_EQ(r.front().keyframe_id, 6);
  EXPECT_EQ(r.front().augment_index, 1);
  EXPECT_EQ(r.front().xy, b.keyframes[6].xy + Eigen::Vector2d(0.5, 0.0));
}

TEST(DescriptorSearch, AugmentedCopyOfCentreDescriptorIsIgnored)
{
  MapBundle b = makeLineBundle();
  // Keyframe 4: augmented position "not free" (copy of the centre descriptor).
  b.keyframes[4].descriptors[1] = b.keyframes[4].descriptors[0];
  const Descriptor q = b.keyframes[4].descriptors[0];
  PositionPrior prior;
  prior.xy = b.keyframes[4].xy + Eigen::Vector2d(0.5, 0.0);  // only the augmented spot
  prior.radius = 0.1;
  EXPECT_TRUE(searchCandidates(b, q, openSearch(), prior).empty());
  prior.radius = 0.6;
  const auto r = searchCandidates(b, q, openSearch(), prior);
  ASSERT_FALSE(r.empty());
  EXPECT_EQ(r.front().augment_index, 0);
}

TEST(DescriptorSearch, TopKThresholdAndTieBreak)
{
  MapBundle b = makeLineBundle();
  // Keyframes 9, 2 and 5 share one descriptor (all augments): ties by id.
  const Descriptor twin = randomDescriptor(999);
  for (const int id : {9, 2, 5}) {
    b.keyframes[static_cast<std::size_t>(id)].descriptors = {twin, twin};
  }
  std::reverse(b.keyframes.begin(), b.keyframes.end());  // storage order must not matter
  SearchParams p = openSearch();
  p.top_k = 4;
  const auto r = searchCandidates(b, twin, p, std::nullopt);
  ASSERT_EQ(r.size(), 4U);
  EXPECT_EQ(r[0].keyframe_id, 2);
  EXPECT_EQ(r[1].keyframe_id, 5);
  EXPECT_EQ(r[2].keyframe_id, 9);
  EXPECT_NEAR(r[0].distance, 0.0, 1e-6);
  EXPECT_NEAR(r[2].distance, 0.0, 1e-6);
  EXPECT_GE(r[3].distance, r[2].distance);

  p.top_k = 50;
  p.distance_threshold = 1e-3;
  const auto only_twins = searchCandidates(b, twin, p, std::nullopt);
  ASSERT_EQ(only_twins.size(), 3U);
  EXPECT_EQ(only_twins[2].keyframe_id, 9);

  p.top_k = 0;
  EXPECT_THROW(searchCandidates(b, twin, p, std::nullopt), std::invalid_argument);
  EXPECT_THROW(
    searchCandidates(b, Descriptor::Zero(3, 3), openSearch(), std::nullopt),
    std::invalid_argument);
}

TEST(DescriptorSearch, PriorRadiusAndYawGate)
{
  const MapBundle b = makeLineBundle();
  const double width = sectorWidth(kSectors);
  const Descriptor q = shifted(b.keyframes[3].descriptors[0], 4);  // yaw = 4 sectors
  const double true_yaw = 4.0 * width;

  PositionPrior prior;
  prior.xy = b.keyframes[3].xy;
  prior.radius = 1.0;
  auto r = searchCandidates(b, q, openSearch(), prior);
  ASSERT_FALSE(r.empty());
  for (const auto & c : r) {
    EXPECT_LE((c.xy - prior.xy).norm(), 1.0 + 1e-9);
    EXPECT_EQ(c.source, CandidateSource::kLocal);
    EXPECT_EQ(c.keyframe_id, 3);
  }
  EXPECT_EQ(r.front().keyframe_id, 3);

  // Prior far from the keyframe: nothing left.
  prior.xy = Eigen::Vector2d(100.0, 100.0);
  EXPECT_TRUE(searchCandidates(b, q, openSearch(), prior).empty());

  // Yaw gate: a matching heading keeps the candidate, a contradicting one drops it.
  prior.xy = b.keyframes[3].xy;
  prior.yaw = true_yaw + 0.05;
  prior.yaw_sigma = 0.1;
  r = searchCandidates(b, q, openSearch(), prior);
  ASSERT_FALSE(r.empty());
  EXPECT_EQ(r.front().keyframe_id, 3);
  prior.yaw = true_yaw + 2.0;
  // The matching descriptor (yaw 2.0 rad off the prior) is gone; whatever is
  // left (the keyframe's other augmented descriptor) respects the gate.
  const double gate = std::max(3.0 * prior.yaw_sigma, 2.0 * width);
  for (const auto & c : searchCandidates(b, q, openSearch(), prior)) {
    EXPECT_NE(c.augment_index, 0);
    EXPECT_LE(std::abs(wrapAngle(c.yaw_seed - *prior.yaw)), gate + 1e-12);
  }
  // Gate can be disabled.
  SearchParams no_gate = openSearch();
  no_gate.yaw_gate_sigmas = 0.0;
  EXPECT_FALSE(searchCandidates(b, q, no_gate, prior).empty());

  PositionPrior bad;
  bad.xy = Eigen::Vector2d(std::nan(""), 0.0);
  EXPECT_THROW(searchCandidates(b, q, openSearch(), bad), std::invalid_argument);
  bad.xy = Eigen::Vector2d::Zero();
  bad.radius = -1.0;
  EXPECT_THROW(searchCandidates(b, q, openSearch(), bad), std::invalid_argument);
}

TEST(DescriptorSearch, LocalThenGlobalOrdering)
{
  const MapBundle b = makeLineBundle();
  const Descriptor q = b.keyframes[2].descriptors[0];  // global best is keyframe 2 (x = 6)

  PositionPrior prior;
  prior.xy = b.keyframes[8].xy;  // x = 24
  prior.radius = 1.0;

  const auto r = searchLocalThenGlobal(b, q, openSearch(), prior, 3);
  ASSERT_EQ(r.size(), 4U);
  EXPECT_EQ(r[0].keyframe_id, 8);
  EXPECT_EQ(r[0].source, CandidateSource::kLocal);
  EXPECT_EQ(r[1].keyframe_id, 2);  // best global candidate
  EXPECT_NEAR(r[1].distance, 0.0, 1e-6);
  std::set<int> ids;
  for (std::size_t i = 0; i < r.size(); ++i) {
    EXPECT_TRUE(ids.insert(r[i].keyframe_id).second);
    if (i > 0) {
      EXPECT_EQ(r[i].source, CandidateSource::kGlobal);
    }
    if (i > 1) {
      EXPECT_LE(r[i - 1].distance, r[i].distance);
    }
  }

  // Zero fallback: local only. No prior: plain global search.
  EXPECT_EQ(searchLocalThenGlobal(b, q, openSearch(), prior, 0).size(), 1U);
  const auto global = searchLocalThenGlobal(b, q, openSearch(), std::nullopt, 3);
  EXPECT_EQ(global.size(), b.keyframes.size());
  for (const auto & c : global) {
    EXPECT_EQ(c.source, CandidateSource::kGlobal);
  }
  EXPECT_EQ(global.front().keyframe_id, 2);

  // A local result is never repeated in the global tail.
  prior.xy = b.keyframes[2].xy;
  prior.radius = 1.0;
  const auto again = searchLocalThenGlobal(b, q, openSearch(), prior, 5);
  std::set<int> again_ids;
  for (const auto & c : again) {
    EXPECT_TRUE(again_ids.insert(c.keyframe_id).second);
  }
  EXPECT_EQ(again.front().keyframe_id, 2);
  EXPECT_EQ(again.front().source, CandidateSource::kLocal);
  EXPECT_EQ(again.size(), 6U);
}

TEST(DescriptorSearch, YawHypothesesAreDeterministic)
{
  constexpr double kPi = 3.14159265358979323846;
  Candidate c;
  c.yaw_seed = 0.1;
  const auto a = yawHypotheses(c, 6);
  const auto b = yawHypotheses(c, 6);
  EXPECT_EQ(a, b);
  ASSERT_EQ(a.size(), 6U);  // seed + 5 sweep angles (0 is covered by the seed)
  EXPECT_DOUBLE_EQ(a[0], 0.1);
  EXPECT_NEAR(a[1], kPi / 3.0, 1e-12);
  EXPECT_NEAR(a[2], 2.0 * kPi / 3.0, 1e-12);
  EXPECT_NEAR(std::abs(a[3]), kPi, 1e-12);
  EXPECT_NEAR(a[4], -2.0 * kPi / 3.0, 1e-12);
  EXPECT_NEAR(a[5], -kPi / 3.0, 1e-12);
  for (const double yaw : a) {
    EXPECT_LE(std::abs(yaw), kPi + 1e-12);
  }

  // Seed between two sweep values keeps both; seed is always first.
  c.yaw_seed = kPi / 6.0 + 0.01 + 2.0 * kPi;  // unwrapped input
  const auto mid = yawHypotheses(c, 6);
  EXPECT_EQ(mid.size(), 7U);
  EXPECT_NEAR(mid[0], kPi / 6.0 + 0.01, 1e-9);

  // Seed close to a sweep value replaces it.
  c.yaw_seed = kPi / 3.0 + 0.05;
  const auto near_sweep = yawHypotheses(c, 6);
  EXPECT_EQ(near_sweep.size(), 6U);
  for (std::size_t i = 1; i < near_sweep.size(); ++i) {
    EXPECT_GT(std::abs(wrapAngle(near_sweep[i] - c.yaw_seed)), 0.25 * kPi / 3.0);
  }

  EXPECT_EQ(yawHypotheses(c, 0).size(), 1U);
  // One sweep value (angle 0) lies within a quarter spacing (pi / 2) of the seed.
  EXPECT_EQ(yawHypotheses(c, 1).size(), 1U);
}

// ---------------------------------------------------------------- builder pieces

TEST(BundleBuilder, VoxelDownsampleAndGroundEstimate)
{
  Cloud c;
  for (int i = 0; i < 100; ++i) {
    c.emplace_back(0.01F * static_cast<float>(i % 10), 0.0F, 0.01F * static_cast<float>(i / 10));
  }
  const Cloud centroid = voxelDownsampleCentroid(c, 1.0);
  ASSERT_EQ(centroid.size(), 1U);
  EXPECT_NEAR(centroid[0].x(), 0.045F, 1e-5F);
  const Cloud top = voxelDownsampleTop(c, 1.0);
  ASSERT_EQ(top.size(), 1U);
  EXPECT_NEAR(top[0].z(), 0.09F, 1e-6F);
  EXPECT_EQ(voxelDownsampleCentroid(c, 0.0).size(), c.size());

  EXPECT_THROW(estimateGroundZ({}), std::invalid_argument);
  Cloud floor_and_walls;
  std::mt19937 rng(3);
  std::normal_distribution<float> noise(0.0F, 0.01F);
  for (int i = 0; i < 5000; ++i) {
    floor_and_walls.emplace_back(0.0F, 0.0F, -1.2F + noise(rng));
  }
  for (int i = 0; i < 3000; ++i) {
    floor_and_walls.emplace_back(0.0F, 0.0F, -1.2F + 0.3F + 0.0004F * static_cast<float>(i));
  }
  floor_and_walls.emplace_back(0.0F, 0.0F, -5.0F);  // outlier below the floor
  EXPECT_NEAR(estimateGroundZ(floor_and_walls), -1.2, 0.03);
}

TEST(BundleBuilder, VirtualScanCullsHiddenPointsButSeesOverLowObstacles)
{
  VirtualScanParams sp;  // sensor 0.66 m
  // Tall wall at x = 5, a far wall behind it at x = 12, a low box at y = 6 and
  // a high wall behind the low box at y = 12.
  Cloud pts;
  addSegment(pts, {5.0F, -1.0F}, {5.0F, 1.0F}, 0.2F, 2.0F);
  addSegment(pts, {12.0F, -1.0F}, {12.0F, 1.0F}, 0.2F, 2.0F);
  addSegment(pts, {-1.0F, 6.0F}, {1.0F, 6.0F}, 0.2F, 0.5F);
  addSegment(pts, {-1.0F, 12.0F}, {1.0F, 12.0F}, 0.2F, 2.0F);
  const ScanCloud cloud(pts, 4.0);
  const Cloud scan = generateVirtualScan(cloud, {0.0, 0.0}, sp);
  int near_wall = 0;
  int far_wall = 0;
  int behind_low_box = 0;
  int low_box = 0;
  for (const auto & p : scan) {
    near_wall += std::abs(p.x() - 5.0F) < 1e-3F ? 1 : 0;
    far_wall += std::abs(p.x() - 12.0F) < 1e-3F ? 1 : 0;
    low_box += std::abs(p.y() - 6.0F) < 1e-3F ? 1 : 0;
    behind_low_box += std::abs(p.y() - 12.0F) < 1e-3F ? 1 : 0;
  }
  EXPECT_GT(near_wall, 0);
  EXPECT_EQ(far_wall, 0);       // hidden behind the tall wall
  EXPECT_GT(low_box, 0);
  EXPECT_GT(behind_low_box, 0); // sensor sees over the 0.5 m box
  // Output is relative to the position.
  const Cloud moved = generateVirtualScan(cloud, {1.0, 0.0}, sp);
  ASSERT_FALSE(moved.empty());
  float min_x = 1e9F;
  for (const auto & p : moved) {
    min_x = std::min(min_x, std::abs(p.x() - 4.0F));
  }
  EXPECT_LT(min_x, 1e-3F);
}

TEST(BundleBuilder, InvalidInputsAreRejected)
{
  BundleBuildParams p = buildParams();
  EXPECT_THROW(generateBundleFromCloud({}, p), std::invalid_argument);
  Cloud floor_only;
  addFloor(floor_only, 0.0F, 0.0F, 5.0F, 5.0F);
  p.step = 0.0;
  EXPECT_THROW(generateBundleFromCloud(floor_only, p), std::invalid_argument);
  p = buildParams();
  p.augment_count = 0;
  EXPECT_THROW(generateBundleFromCloud(floor_only, p), std::invalid_argument);
  p = buildParams();
  p.ground_z = 10.0;  // no ground support anywhere
  EXPECT_THROW(generateBundleFromCloud(floor_only, p), std::invalid_argument);
  p = buildParams();
  EXPECT_NO_THROW(generateBundleFromCloud(floor_only, p));
}

}  // namespace
}  // namespace small_gicp_relocalization
