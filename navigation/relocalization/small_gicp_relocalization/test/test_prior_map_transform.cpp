// Copyright 2026 Lihan Chen
// Licensed under the Apache License, Version 2.0.

#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "small_gicp_relocalization/prior_map_transform.hpp"

namespace small_gicp_relocalization
{
namespace
{

TEST(PriorMapTransform, IdentityLeavesPointUnchanged)
{
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.emplace_back(1.0F, -2.0F, 3.0F);

  transformPriorCloudToMap(
    cloud, parsePriorMapTransform({0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0}));

  EXPECT_NEAR(cloud.front().x, 1.0, 1e-6);
  EXPECT_NEAR(cloud.front().y, -2.0, 1e-6);
  EXPECT_NEAR(cloud.front().z, 3.0, 1e-6);
}

TEST(PriorMapTransform, SimulationTransformMovesDatabasePointsIntoMap)
{
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.emplace_back(0.0F, 0.0F, 0.0F);
  cloud.emplace_back(1.0F, 0.0F, 0.0F);
  const auto transform = parsePriorMapTransform(
    {3.35, -4.3, 0.0, 0.0, 0.0, -0.7071067811865475, 0.7071067811865476});

  transformPriorCloudToMap(cloud, transform);

  EXPECT_NEAR(cloud[0].x, 3.35, 1e-6);
  EXPECT_NEAR(cloud[0].y, -4.3, 1e-6);
  EXPECT_NEAR(cloud[0].z, 0.0, 1e-6);
  EXPECT_NEAR(cloud[1].x, 3.35, 1e-6);
  EXPECT_NEAR(cloud[1].y, -5.3, 1e-6);
  EXPECT_NEAR(cloud[1].z, 0.0, 1e-6);
}

TEST(PriorMapTransform, ParserNormalizesQuaternion)
{
  const auto transform =
    parsePriorMapTransform({1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 2.0});

  EXPECT_TRUE(transform.rotation().isApprox(Eigen::Matrix3d::Identity(), 1e-12));
}

TEST(PriorMapTransform, ParserRejectsInvalidParameters)
{
  EXPECT_THROW(parsePriorMapTransform({0.0, 0.0}), std::invalid_argument);
  EXPECT_THROW(
    parsePriorMapTransform(
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, std::numeric_limits<double>::infinity()}),
    std::invalid_argument);
  EXPECT_THROW(
    parsePriorMapTransform({0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}),
    std::invalid_argument);
}

}  // namespace
}  // namespace small_gicp_relocalization
