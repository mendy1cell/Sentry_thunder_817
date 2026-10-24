// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

// buildGicpTarget(): the one path that turns map points into the registration
// target, used for the prior map at startup and for every self map rebuild.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <thread>
#include <vector>

#include "small_gicp/factors/gicp_factor.hpp"
#include "small_gicp/pcl/pcl_point_traits.hpp"
#include "small_gicp/registration/reduction_omp.hpp"
#include "small_gicp/registration/registration.hpp"
#include "small_gicp_relocalization/gicp_target.hpp"

namespace small_gicp_relocalization
{
namespace
{

// A 12 x 8 m room (2 m high walls, one point every 5 cm along x / y and 10 cm in z)
// with an L-shaped partition, so that all of x, y and yaw are observable.
std::vector<Eigen::Vector3f> roomPoints()
{
  std::vector<Eigen::Vector3f> points;
  const auto wall = [&points](double x0, double y0, double x1, double y1) {
      const double length = std::hypot(x1 - x0, y1 - y0);
      const int steps = static_cast<int>(length / 0.05);
      for (int i = 0; i <= steps; ++i) {
        const double t = static_cast<double>(i) / steps;
        for (int k = 0; k <= 20; ++k) {
          points.emplace_back(
            static_cast<float>(x0 + t * (x1 - x0)), static_cast<float>(y0 + t * (y1 - y0)),
            static_cast<float>(0.1 * k));
        }
      }
    };
  wall(0, 0, 12, 0);
  wall(12, 0, 12, 8);
  wall(12, 8, 0, 8);
  wall(0, 8, 0, 0);
  wall(4, 0, 4, 4);
  wall(4, 4, 7, 4);
  return points;
}

pcl::PointCloud<pcl::PointXYZ> toCloud(const std::vector<Eigen::Vector3f> & points)
{
  pcl::PointCloud<pcl::PointXYZ> cloud;
  for (const Eigen::Vector3f & p : points) {
    cloud.push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
  }
  return cloud;
}

TEST(GicpTarget, EmptyInputGivesNoTarget)
{
  EXPECT_EQ(buildGicpTarget(pcl::PointCloud<pcl::PointXYZ>(), 0.25F, 10, 2), nullptr);
  EXPECT_EQ(buildGicpTarget(std::vector<Eigen::Vector3f>(), 0.25F, 10, 2), nullptr);
}

TEST(GicpTarget, TooFewVoxelsGiveNoTarget)
{
  // Ten points in one 0.25 m voxel: one sampled point, fewer than num_neighbors + 1.
  std::vector<Eigen::Vector3f> points;
  for (int i = 0; i < 10; ++i) {
    points.emplace_back(0.01F * static_cast<float>(i), 0.0F, 0.0F);
  }
  EXPECT_EQ(buildGicpTarget(points, 0.25F, 10, 2), nullptr);
  // The same points with a finer grid are enough for 3 neighbours.
  EXPECT_NE(buildGicpTarget(points, 0.02F, 3, 2), nullptr);
}

TEST(GicpTarget, BuildsSampledCloudWithCovariancesAndTree)
{
  const std::vector<Eigen::Vector3f> points = roomPoints();
  const auto target = buildGicpTarget(points, 0.25F, 10, 2);
  ASSERT_NE(target, nullptr);
  ASSERT_NE(target->cloud, nullptr);
  ASSERT_NE(target->tree, nullptr);
  EXPECT_EQ(target->size(), target->cloud->size());
  EXPECT_GT(target->size(), 500U);
  EXPECT_LT(target->size(), points.size() / 5U);
  for (const auto & p : target->cloud->points) {
    ASSERT_TRUE(p.getVector4fMap().allFinite());
    ASSERT_TRUE(p.getCovariance4fMap().allFinite());
  }
  // The tree answers on the cloud it was built from: a map point finds itself.
  const auto & query = target->cloud->points[target->size() / 2];
  size_t index = 0;
  double sq_dist = 1.0;
  EXPECT_EQ(
    target->tree->nearest_neighbor_search(
      Eigen::Vector4d(query.x, query.y, query.z, 1.0), &index, &sq_dist),
    1U);
  EXPECT_NEAR(sq_dist, 0.0, 1e-9);
}

TEST(GicpTarget, VectorAndCloudOverloadsAgreeAndSkipNonFinitePoints)
{
  std::vector<Eigen::Vector3f> points = roomPoints();
  const auto from_cloud = buildGicpTarget(toCloud(points), 0.25F, 10, 2);
  points.emplace_back(std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F);
  points.emplace_back(1.0F, std::numeric_limits<float>::infinity(), 0.0F);
  const auto from_vector = buildGicpTarget(points, 0.25F, 10, 2);
  ASSERT_NE(from_cloud, nullptr);
  ASSERT_NE(from_vector, nullptr);
  EXPECT_EQ(from_vector->size(), from_cloud->size());
}

TEST(GicpTarget, ThreadCountDoesNotChangeTheResultAndZeroMeansOne)
{
  const std::vector<Eigen::Vector3f> points = roomPoints();
  const auto one = buildGicpTarget(points, 0.25F, 10, 1);
  const auto four = buildGicpTarget(points, 0.25F, 10, 4);
  const auto zero = buildGicpTarget(points, 0.25F, 10, 0);
  ASSERT_NE(one, nullptr);
  ASSERT_NE(four, nullptr);
  ASSERT_NE(zero, nullptr);
  EXPECT_EQ(one->size(), four->size());
  EXPECT_EQ(one->size(), zero->size());
}

// The target is a plain registration target: a shifted copy of the room aligns back.
TEST(GicpTarget, IsAUsableGicpTarget)
{
  const std::vector<Eigen::Vector3f> points = roomPoints();
  const auto target = buildGicpTarget(points, 0.25F, 10, 2);
  ASSERT_NE(target, nullptr);
  // The source is the same room seen from a frame that is 0.3 m / 0.1 rad off.
  Eigen::Isometry3d source_to_map = Eigen::Isometry3d::Identity();
  source_to_map.translation() << 0.3, -0.2, 0.0;
  source_to_map.linear() = Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Isometry3d map_to_source = source_to_map.inverse();
  std::vector<Eigen::Vector3f> source_points;
  for (const Eigen::Vector3f & p : points) {
    source_points.push_back((map_to_source * p.cast<double>()).cast<float>());
  }
  const auto source = buildGicpTarget(source_points, 0.25F, 10, 2);
  ASSERT_NE(source, nullptr);

  small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP> reg;
  reg.reduction.num_threads = 2;
  reg.rejector.max_dist_sq = 1.0;
  const auto result =
    reg.align(*target->cloud, *source->cloud, *target->tree, Eigen::Isometry3d::Identity());
  ASSERT_TRUE(result.converged);
  EXPECT_LT((result.T_target_source.translation() - source_to_map.translation()).norm(), 0.05);
  EXPECT_LT(
    Eigen::AngleAxisd(result.T_target_source.rotation() * source_to_map.rotation().transpose())
    .angle(), 0.01);
}

// The pointers can be copied around and the cloud outlives the builder call.
TEST(GicpTarget, TargetIsSharedAndImmutableAcrossThreads)
{
  const auto target = buildGicpTarget(roomPoints(), 0.25F, 10, 2);
  ASSERT_NE(target, nullptr);
  std::vector<std::thread> threads;
  std::vector<int> hits(4, 0);
  for (int t = 0; t < 4; ++t) {
    threads.emplace_back([&target, &hits, t] {
        const std::shared_ptr<const GicpTarget> copy = target;
        for (std::size_t i = 0; i < copy->size(); i += 7) {
          const auto & q = copy->cloud->points[i];
          size_t index = 0;
          double sq_dist = 0.0;
          if (copy->tree->nearest_neighbor_search(
              Eigen::Vector4d(q.x, q.y, q.z, 1.0), &index, &sq_dist) == 1U && sq_dist < 1e-9)
          {
            ++hits[static_cast<std::size_t>(t)];
          }
        }
      });
  }
  for (auto & thread : threads) {
    thread.join();
  }
  for (const int h : hits) {
    EXPECT_EQ(h, hits.front());
    EXPECT_GT(h, 50);
  }
}

}  // namespace
}  // namespace small_gicp_relocalization
