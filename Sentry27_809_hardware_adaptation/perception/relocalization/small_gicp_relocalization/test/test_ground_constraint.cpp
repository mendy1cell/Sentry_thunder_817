// Copyright 2026 Lihan Chen
// Licensed under the Apache License, Version 2.0.

#include <cmath>

#include <gtest/gtest.h>

#include "small_gicp_relocalization/ground_constraint.hpp"

namespace small_gicp_relocalization
{
namespace
{

TEST(GroundConstraint, LevelsComposedBasePoseWhilePreservingPlanarPose)
{
  Eigen::Isometry3d map_to_odom = Eigen::Isometry3d::Identity();
  map_to_odom.translation() << 5.1, -2.3, 1.1;
  map_to_odom.linear() =
    (Eigen::AngleAxisd(-1.57, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(-0.52, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(0.02, Eigen::Vector3d::UnitX())).toRotationMatrix();

  Eigen::Isometry3d odom_to_base = Eigen::Isometry3d::Identity();
  odom_to_base.translation() << -0.117, -0.005, -0.312;
  odom_to_base.linear() =
    (Eigen::AngleAxisd(-0.0001, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(-0.001, Eigen::Vector3d::UnitX())).toRotationMatrix();

  const Eigen::Isometry3d raw_map_to_base = map_to_odom * odom_to_base;
  const Eigen::Isometry3d constrained =
    constrainMapToOdomToGround(map_to_odom, odom_to_base, 0.0);
  const Eigen::Isometry3d grounded_base = constrained * odom_to_base;

  EXPECT_NEAR(grounded_base.translation().x(), raw_map_to_base.translation().x(), 1e-9);
  EXPECT_NEAR(grounded_base.translation().y(), raw_map_to_base.translation().y(), 1e-9);
  EXPECT_NEAR(grounded_base.translation().z(), 0.0, 1e-9);
  EXPECT_NEAR(
    std::atan2(grounded_base.rotation()(1, 0), grounded_base.rotation()(0, 0)),
    std::atan2(raw_map_to_base.rotation()(1, 0), raw_map_to_base.rotation()(0, 0)), 1e-9);
  EXPECT_NEAR(grounded_base.rotation()(2, 0), 0.0, 1e-9);
  EXPECT_NEAR(grounded_base.rotation()(2, 1), 0.0, 1e-9);
  EXPECT_NEAR(grounded_base.rotation()(0, 2), 0.0, 1e-9);
  EXPECT_NEAR(grounded_base.rotation()(1, 2), 0.0, 1e-9);
  EXPECT_NEAR(grounded_base.rotation()(2, 2), 1.0, 1e-9);
}

TEST(GroundConstraint, RejectsDiscontinuousPlanarRegistrationCorrection)
{
  Eigen::Isometry3d reference = Eigen::Isometry3d::Identity();
  reference.translation() << 4.3, -3.4, 0.3;
  reference.linear() =
    Eigen::AngleAxisd(-1.57, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  Eigen::Isometry3d nearby = reference;
  nearby.translation().x() += 0.25;
  nearby.linear() =
    Eigen::AngleAxisd(-1.48, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  Eigen::Isometry3d flipped = Eigen::Isometry3d::Identity();
  flipped.translation() << 3.3, -4.3, 0.3;
  flipped.linear() =
    Eigen::AngleAxisd(1.57, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  EXPECT_TRUE(correctionWithinPlanarLimits(reference, nearby, 1.5, 0.52));
  EXPECT_FALSE(correctionWithinPlanarLimits(reference, flipped, 1.5, 0.52));
}

}  // namespace
}  // namespace small_gicp_relocalization
