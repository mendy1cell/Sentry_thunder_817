// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include <optional>

#include <gtest/gtest.h>

#include "small_gicp_relocalization/ground_constraint.hpp"
#include "small_gicp_relocalization/initial_guess.hpp"

namespace small_gicp_relocalization
{
namespace
{

Eigen::Isometry3d planar(double x, double y, double yaw)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() << x, y, 0.0;
  pose.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return pose;
}

constexpr double kMaxTranslation = 2.0;
constexpr double kMaxYaw = 0.7853981633974483;

TEST(InitialGuess, InitPoseFirstAlignmentEnforcesCorrectionLimits)
{
  // Given: no accepted result and no seed, only the configured init_pose.
  const Eigen::Isometry3d init_pose = planar(1.0, 2.0, 0.3);
  const InitialGuess selected =
    selectInitialGuess(false, planar(9.0, 9.0, 0.0), std::nullopt, init_pose, false);

  // Then: init_pose is the guess and the first alignment is bounded by it, so
  // a registration that slid to the mirrored half of the field is rejected.
  EXPECT_TRUE(selected.available);
  EXPECT_TRUE(selected.enforce_correction_limits);
  EXPECT_TRUE(selected.guess.isApprox(init_pose));
  EXPECT_TRUE(correctionWithinPlanarLimits(
      selected.guess, planar(1.5, 2.4, 0.5), kMaxTranslation, kMaxYaw));
  EXPECT_FALSE(correctionWithinPlanarLimits(
      selected.guess, planar(27.0, 14.0, 3.4), kMaxTranslation, kMaxYaw));
}

TEST(InitialGuess, RequireSeedBlocksInitPoseFallback)
{
  const InitialGuess selected = selectInitialGuess(
    false, Eigen::Isometry3d::Identity(), std::nullopt, planar(1.0, 0.0, 0.0), true);
  EXPECT_FALSE(selected.available);
}

TEST(InitialGuess, PriorityIsAcceptedThenSeedThenInitPose)
{
  const Eigen::Isometry3d accepted = planar(3.0, 0.0, 0.0);
  const Eigen::Isometry3d seed = planar(0.0, 4.0, 1.0);
  const Eigen::Isometry3d init_pose = planar(-1.0, -1.0, -1.0);

  const InitialGuess with_result = selectInitialGuess(true, accepted, seed, init_pose, true);
  EXPECT_TRUE(with_result.guess.isApprox(accepted));
  EXPECT_TRUE(with_result.available);
  EXPECT_TRUE(with_result.enforce_correction_limits);

  const InitialGuess with_seed = selectInitialGuess(false, accepted, seed, init_pose, true);
  EXPECT_TRUE(with_seed.guess.isApprox(seed));
  EXPECT_TRUE(with_seed.available);
  EXPECT_TRUE(with_seed.enforce_correction_limits);

  // A stale accepted-result buffer must not leak into the init_pose fallback.
  const InitialGuess fallback = selectInitialGuess(false, accepted, std::nullopt, init_pose, false);
  EXPECT_TRUE(fallback.guess.isApprox(init_pose));
}

}  // namespace
}  // namespace small_gicp_relocalization
