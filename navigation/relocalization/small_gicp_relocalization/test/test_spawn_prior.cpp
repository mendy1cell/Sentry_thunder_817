// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "small_gicp_relocalization/spawn_prior.hpp"

namespace small_gicp_relocalization
{
namespace
{

double yawOf(const Eigen::Isometry3d & pose)
{
  return std::atan2(pose.rotation()(1, 0), pose.rotation()(0, 0));
}

TEST(SpawnPrior, SelectsConfiguredSide)
{
  const std::vector<double> red{1.0, 2.0, 0.5};
  const std::vector<double> blue{26.0, 13.0, -2.6};

  const Eigen::Isometry3d red_pose = spawnPriorMapToBase("red", red, blue, 0.1);
  EXPECT_NEAR(red_pose.translation().x(), 1.0, 1e-12);
  EXPECT_NEAR(red_pose.translation().y(), 2.0, 1e-12);
  EXPECT_NEAR(red_pose.translation().z(), 0.1, 1e-12);
  EXPECT_NEAR(yawOf(red_pose), 0.5, 1e-12);

  const Eigen::Isometry3d blue_pose = spawnPriorMapToBase("blue", red, blue, 0.1);
  EXPECT_NEAR(blue_pose.translation().x(), 26.0, 1e-12);
  EXPECT_NEAR(blue_pose.translation().y(), 13.0, 1e-12);
  EXPECT_NEAR(yawOf(blue_pose), -2.6, 1e-12);
}

TEST(SpawnPrior, RejectsBadConfiguration)
{
  const std::vector<double> ok{0.0, 0.0, 0.0};
  EXPECT_THROW(spawnPriorMapToBase("green", ok, ok, 0.0), std::invalid_argument);
  EXPECT_THROW(spawnPriorMapToBase("Red", ok, ok, 0.0), std::invalid_argument);
  EXPECT_THROW(spawnPriorMapToBase("red", {1.0, 2.0}, ok, 0.0), std::invalid_argument);
  EXPECT_THROW(spawnPriorMapToBase("blue", ok, {1.0, 2.0, 3.0, 4.0}, 0.0), std::invalid_argument);
  EXPECT_THROW(
    spawnPriorMapToBase("red", {std::nan(""), 0.0, 0.0}, ok, 0.0), std::invalid_argument);
  EXPECT_THROW(
    spawnPriorMapToBase("red", ok, ok, std::numeric_limits<double>::infinity()),
    std::invalid_argument);
  // The unselected side is not validated.
  EXPECT_NO_THROW(spawnPriorMapToBase("red", ok, {1.0}, 0.0));
}

TEST(SpawnPrior, MapToOdomComposesWithCurrentOdomToBase)
{
  // Given: the robot sits at map pose (4, 1, yaw 0.7) and LIO says odom->base
  // is (2, -1, yaw 0.2).
  const Eigen::Isometry3d map_to_base =
    spawnPriorMapToBase("red", {4.0, 1.0, 0.7}, {0.0, 0.0, 0.0}, 0.0);
  Eigen::Isometry3d odom_to_base = Eigen::Isometry3d::Identity();
  odom_to_base.translation() << 2.0, -1.0, 0.0;
  odom_to_base.linear() = Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  const Eigen::Isometry3d map_to_odom =
    mapToOdomFromBasePose(map_to_base, odom_to_base.inverse());

  // Then: map->odom * odom->base reproduces the requested map->base pose.
  EXPECT_TRUE((map_to_odom * odom_to_base).isApprox(map_to_base, 1e-9));
}

}  // namespace
}  // namespace small_gicp_relocalization
