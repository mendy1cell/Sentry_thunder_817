// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "small_gicp_relocalization/pose2.hpp"

namespace small_gicp_relocalization
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

TEST(Pose2, WrapAngleStaysInRangeAndKeepsEquivalence)
{
  EXPECT_NEAR(wrapAngle(0.3), 0.3, 1e-12);
  EXPECT_NEAR(wrapAngle(kPi + 0.1), -kPi + 0.1, 1e-12);
  EXPECT_NEAR(wrapAngle(-kPi - 0.1), kPi - 0.1, 1e-12);
  EXPECT_NEAR(wrapAngle(7.0 * kPi + 0.2), -kPi + 0.2, 1e-9);
  EXPECT_NEAR(wrapAngle(-100.0 * kPi + 0.5), 0.5, 1e-9);
  for (double a = -20.0; a < 20.0; a += 0.37) {
    const double w = wrapAngle(a);
    EXPECT_LE(std::abs(w), kPi + 1e-12);
    EXPECT_NEAR(std::cos(w), std::cos(a), 1e-12);
    EXPECT_NEAR(std::sin(w), std::sin(a), 1e-12);
  }
  EXPECT_TRUE(std::isnan(wrapAngle(std::numeric_limits<double>::infinity())));
}

TEST(Pose2, IsometryRoundTrip)
{
  const Pose2 p{1.5, -2.5, -2.9};
  const Eigen::Isometry3d t = toIsometry(p, 0.7);
  EXPECT_NEAR(t.translation().z(), 0.7, 1e-12);
  const Pose2 q = fromIsometry(t);
  EXPECT_NEAR(q.x, p.x, 1e-12);
  EXPECT_NEAR(q.y, p.y, 1e-12);
  EXPECT_NEAR(q.yaw, p.yaw, 1e-12);
}

TEST(Pose2, FromIsometryProjectsOutHeightAndTilt)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translation() << 3.0, 4.0, 9.0;
  t.linear() = (Eigen::AngleAxisd(0.8, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(-0.03, Eigen::Vector3d::UnitX())).toRotationMatrix();
  const Pose2 p = fromIsometry(t);
  EXPECT_NEAR(p.x, 3.0, 1e-12);
  EXPECT_NEAR(p.y, 4.0, 1e-12);
  EXPECT_NEAR(p.yaw, 0.8, 1e-3);  // small tilt only perturbs the heading slightly
}

TEST(Pose2, ApplyPlanarPoseKeepsHeightAndTilt)
{
  Eigen::Isometry3d ref = Eigen::Isometry3d::Identity();
  ref.translation() << 1.0, 2.0, 0.4;
  ref.linear() = (Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(0.04, Eigen::Vector3d::UnitY())).toRotationMatrix();
  const Pose2 target{-3.0, 5.0, 3.0};
  const Eigen::Isometry3d t = applyPlanarPose(target, ref);
  EXPECT_NEAR(t.translation().z(), 0.4, 1e-12);
  const Pose2 back = fromIsometry(t);
  EXPECT_NEAR(back.x, -3.0, 1e-12);
  EXPECT_NEAR(back.y, 5.0, 1e-12);
  EXPECT_NEAR(wrapAngle(back.yaw - 3.0), 0.0, 1e-9);
  // The tilt (rotation relative to the yaw-only frame) is unchanged.
  const Eigen::Matrix3d tilt_ref = toIsometry(fromIsometry(ref)).linear().transpose() * ref.linear();
  const Eigen::Matrix3d tilt_new = toIsometry(back).linear().transpose() * t.linear();
  EXPECT_LT((tilt_ref - tilt_new).norm(), 1e-9);
}

TEST(Pose2, ApplyPlanarPoseAcrossPiBoundary)
{
  const Eigen::Isometry3d ref = toIsometry(Pose2{0.0, 0.0, 3.1});
  const Eigen::Isometry3d t = applyPlanarPose(Pose2{1.0, 1.0, -3.1}, ref);
  EXPECT_NEAR(wrapAngle(fromIsometry(t).yaw + 3.1), 0.0, 1e-9);
}

TEST(Pose2, VectorConversion)
{
  const Pose2 p = fromVector(toVector(Pose2{1.0, 2.0, 3.0}));
  EXPECT_DOUBLE_EQ(p.x, 1.0);
  EXPECT_DOUBLE_EQ(p.y, 2.0);
  EXPECT_DOUBLE_EQ(p.yaw, 3.0);
}

}  // namespace
}  // namespace small_gicp_relocalization
