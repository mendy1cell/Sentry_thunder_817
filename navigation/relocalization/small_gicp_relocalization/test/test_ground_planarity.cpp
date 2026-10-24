// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include <gtest/gtest.h>

#include "small_gicp_relocalization/ground_planarity.hpp"

namespace small_gicp_relocalization
{
namespace
{

TEST(GroundPlanarity, UsesConfiguredLimits)
{
  Eigen::Isometry3d map_to_base = Eigen::Isometry3d::Identity();
  map_to_base.translation() << 1.0, 2.0, 0.08;
  map_to_base.linear() = Eigen::AngleAxisd(0.12, Eigen::Vector3d::UnitX()).toRotationMatrix();

  // Default limits (0.05 m, 0.0873 rad) reject both the height and the tilt.
  const GroundPlanarity strict =
    evaluateGroundPlanarity(map_to_base, 0.0, 0.05, 0.08726646259971647);
  EXPECT_NEAR(strict.height_error, 0.08, 1e-12);
  EXPECT_NEAR(strict.tilt, 0.12, 1e-12);
  EXPECT_FALSE(strict.within_limits);

  // Raising only the height limit is not enough: tilt still fails.
  EXPECT_FALSE(evaluateGroundPlanarity(map_to_base, 0.0, 0.1, 0.08726646259971647).within_limits);
  // Raising only the tilt limit is not enough either.
  EXPECT_FALSE(evaluateGroundPlanarity(map_to_base, 0.0, 0.05, 0.2).within_limits);
  // Both relaxed: accepted.
  EXPECT_TRUE(evaluateGroundPlanarity(map_to_base, 0.0, 0.1, 0.2).within_limits);
  // Height is measured against ground_z.
  EXPECT_TRUE(evaluateGroundPlanarity(map_to_base, 0.08, 0.001, 0.2).within_limits);
}

TEST(GroundPlanarity, LimitsAreInclusive)
{
  Eigen::Isometry3d map_to_base = Eigen::Isometry3d::Identity();
  map_to_base.translation().z() = 0.05;
  EXPECT_TRUE(evaluateGroundPlanarity(map_to_base, 0.0, 0.05, 0.1).within_limits);
}

}  // namespace
}  // namespace small_gicp_relocalization
