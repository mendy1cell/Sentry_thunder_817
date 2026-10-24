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

TEST(InitialGuess, PriorityIsSeedThenAcceptedThenInitPose)
{
  const Eigen::Isometry3d accepted = planar(3.0, 0.0, 0.0);
  const Eigen::Isometry3d seed = planar(0.0, 4.0, 1.0);
  const Eigen::Isometry3d init_pose = planar(-1.0, -1.0, -1.0);

  // A pending seed (/initialpose, seed topic, spawn prior) outranks the last
  // accepted result; otherwise it would be ignored forever after first success.
  const InitialGuess with_both = selectInitialGuess(true, accepted, seed, init_pose, true);
  EXPECT_TRUE(with_both.guess.isApprox(seed));
  EXPECT_TRUE(with_both.available);
  EXPECT_TRUE(with_both.enforce_correction_limits);

  const InitialGuess with_result_only =
    selectInitialGuess(true, accepted, std::nullopt, init_pose, true);
  EXPECT_TRUE(with_result_only.guess.isApprox(accepted));
  EXPECT_TRUE(with_result_only.available);
  EXPECT_TRUE(with_result_only.enforce_correction_limits);

  const InitialGuess with_seed = selectInitialGuess(false, accepted, seed, init_pose, true);
  EXPECT_TRUE(with_seed.guess.isApprox(seed));
  EXPECT_TRUE(with_seed.available);
  EXPECT_TRUE(with_seed.enforce_correction_limits);

  // A stale accepted-result buffer must not leak into the init_pose fallback.
  const InitialGuess fallback = selectInitialGuess(false, accepted, std::nullopt, init_pose, false);
  EXPECT_TRUE(fallback.guess.isApprox(init_pose));
}

TEST(InitialGuess, SeedFarFromAcceptedResultIsMeasuredAgainstTheSeed)
{
  // Given: an old accepted result and a seed 10 m away (operator re-placed the robot).
  const Eigen::Isometry3d accepted = planar(0.0, 0.0, 0.0);
  const Eigen::Isometry3d seed = planar(10.0, 5.0, 1.0);
  const InitialGuess selected =
    selectInitialGuess(true, accepted, seed, planar(0.0, 0.0, 0.0), false);
  ASSERT_TRUE(selected.from_seed);
  ASSERT_TRUE(selected.enforce_correction_limits);

  // Then: a registration landing near the seed passes the continuity gate
  // (the node measures against selected.guess) ...
  const Eigen::Isometry3d near_seed = planar(10.4, 5.3, 1.1);
  EXPECT_TRUE(correctionWithinPlanarLimits(selected.guess, near_seed, kMaxTranslation, kMaxYaw));
  // ... whereas measured against the old result it would have been rejected.
  EXPECT_FALSE(correctionWithinPlanarLimits(accepted, near_seed, kMaxTranslation, kMaxYaw));
  // A result that snaps back to the old pose is still a >2 m jump from the seed.
  EXPECT_FALSE(correctionWithinPlanarLimits(selected.guess, accepted, kMaxTranslation, kMaxYaw));
}

TEST(InitialGuess, FromSeedFlagOnlySetForSeeds)
{
  const Eigen::Isometry3d pose = planar(1.0, 1.0, 0.0);
  EXPECT_TRUE(selectInitialGuess(false, pose, pose, pose, false).from_seed);
  EXPECT_TRUE(selectInitialGuess(true, pose, pose, pose, false).from_seed);
  EXPECT_FALSE(selectInitialGuess(true, pose, std::nullopt, pose, false).from_seed);
  EXPECT_FALSE(selectInitialGuess(false, pose, std::nullopt, pose, false).from_seed);
}

TEST(PendingSeed, AcceptedAttemptConsumesSeed)
{
  PendingSeed seed;
  EXPECT_FALSE(seed.pending());
  seed.set(planar(1.0, 2.0, 0.0));
  ASSERT_TRUE(seed.pending());
  EXPECT_FALSE(seed.recordAttempt(seed.generation(), true, 5));
  EXPECT_FALSE(seed.pending());
}

TEST(PendingSeed, RejectedAttemptsRetryUntilBudgetThenDrop)
{
  PendingSeed seed;
  seed.set(planar(1.0, 2.0, 0.0));
  const auto generation = seed.generation();
  // Given max_attempts = 3: two rejected attempts keep the seed ...
  EXPECT_TRUE(seed.recordAttempt(generation, false, 3));
  EXPECT_TRUE(seed.recordAttempt(generation, false, 3));
  EXPECT_EQ(seed.attempts(), 2);
  EXPECT_TRUE(seed.pose()->isApprox(planar(1.0, 2.0, 0.0)));
  // ... the third drops it.
  EXPECT_FALSE(seed.recordAttempt(generation, false, 3));
  EXPECT_FALSE(seed.pending());
}

TEST(PendingSeed, NewSeedResetsBudgetAndIgnoresStaleOutcomes)
{
  PendingSeed seed;
  seed.set(planar(1.0, 0.0, 0.0));
  const auto old_generation = seed.generation();
  EXPECT_TRUE(seed.recordAttempt(old_generation, false, 2));

  // A new seed arrives while the old attempt was still running.
  seed.set(planar(2.0, 0.0, 0.0));
  EXPECT_EQ(seed.attempts(), 0);
  EXPECT_NE(seed.generation(), old_generation);

  // The old attempt's outcome (even accepted) must not consume the new seed.
  EXPECT_TRUE(seed.recordAttempt(old_generation, true, 2));
  EXPECT_TRUE(seed.pending());
  EXPECT_TRUE(seed.pose()->isApprox(planar(2.0, 0.0, 0.0)));
  EXPECT_EQ(seed.attempts(), 0);
}

TEST(PendingSeed, RecordWithoutSeedIsNoop)
{
  PendingSeed seed;
  EXPECT_FALSE(seed.recordAttempt(seed.generation(), false, 1));
}

}  // namespace
}  // namespace small_gicp_relocalization
