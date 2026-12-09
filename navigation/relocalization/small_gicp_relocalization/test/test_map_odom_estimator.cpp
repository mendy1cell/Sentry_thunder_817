// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.
// Modified 2026 Thunder Team

#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>

#include "small_gicp_relocalization/map_odom_estimator.hpp"

namespace small_gicp_relocalization
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

Eigen::MatrixXd axes(std::initializer_list<int> which)
{
  Eigen::MatrixXd b = Eigen::MatrixXd::Zero(3, static_cast<int>(which.size()));
  int c = 0;
  for (int a : which) {
    b(a, c++) = 1.0;
  }
  return b;
}

Eigen::Matrix3d diag(double x, double y, double yaw)
{
  Eigen::Matrix3d m = Eigen::Matrix3d::Zero();
  m.diagonal() << x, y, yaw;
  return m;
}

// A correlated, positive definite covariance.
Eigen::Matrix3d correlatedP()
{
  Eigen::Matrix3d a;
  a << 0.30, 0.05, -0.04, 0.02, 0.25, 0.06, -0.03, 0.01, 0.10;
  return a * a.transpose() + 0.01 * Eigen::Matrix3d::Identity();
}

TEST(Chi2, MatchesKnownQuantilesAtP0001)
{
  EXPECT_NEAR(chi2InverseSurvival(1, 0.001), 10.828, 1e-3);
  EXPECT_NEAR(chi2InverseSurvival(2, 0.001), 13.816, 1e-3);
  EXPECT_NEAR(chi2InverseSurvival(3, 0.001), 16.266, 1e-3);
}

TEST(Chi2, MatchesKnownQuantilesAtOtherProbabilities)
{
  EXPECT_NEAR(chi2InverseSurvival(1, 0.05), 3.841, 1e-3);
  EXPECT_NEAR(chi2InverseSurvival(2, 0.05), 5.991, 1e-3);
  EXPECT_NEAR(chi2InverseSurvival(3, 0.05), 7.815, 1e-3);
  EXPECT_NEAR(chi2InverseSurvival(1, 0.01), 6.635, 1e-3);
  EXPECT_NEAR(chi2InverseSurvival(2, 0.01), 9.210, 1e-3);
  EXPECT_NEAR(chi2InverseSurvival(3, 0.01), 11.345, 1e-3);
  EXPECT_NEAR(chi2InverseSurvival(3, 0.5), 2.366, 1e-3);
}

TEST(Chi2, InverseRoundTripsAndIsMonotonic)
{
  for (int dof = 1; dof <= 3; ++dof) {
    double prev = 0.0;
    for (double p : {0.9, 0.5, 0.1, 1e-2, 1e-3, 1e-6, 1e-10}) {
      const double x = chi2InverseSurvival(dof, p);
      EXPECT_NEAR(chi2Survival(dof, x), p, 1e-9 * p + 1e-15);
      EXPECT_GT(x, prev);
      prev = x;
    }
  }
}

TEST(Chi2, SurvivalEdgesAndInvalidArguments)
{
  EXPECT_DOUBLE_EQ(chi2Survival(2, 0.0), 1.0);
  EXPECT_DOUBLE_EQ(chi2Survival(3, -1.0), 1.0);
  EXPECT_THROW(chi2Survival(0, 1.0), std::invalid_argument);
  EXPECT_THROW(chi2Survival(4, 1.0), std::invalid_argument);
  EXPECT_THROW(chi2InverseSurvival(1, 0.0), std::invalid_argument);
  EXPECT_THROW(chi2InverseSurvival(1, 1.0), std::invalid_argument);
  EXPECT_THROW(chi2InverseSurvival(1, std::numeric_limits<double>::quiet_NaN()),
    std::invalid_argument);
  EXPECT_THROW(chi2InverseSurvival(5, 0.5), std::invalid_argument);
}

TEST(MapOdomEstimator, ConstructorRejectsBadTailProbability)
{
  MapOdomEstimatorParams p;
  p.nis_tail_probability = 0.0;
  EXPECT_THROW(MapOdomEstimator{p}, std::invalid_argument);
  p.nis_tail_probability = 1.5;
  EXPECT_THROW(MapOdomEstimator{p}, std::invalid_argument);
}

TEST(MapOdomEstimator, InitializeSetsStateAndCovariance)
{
  MapOdomEstimator est;
  EXPECT_FALSE(est.initialized());
  est.initialize(Pose2{1.0, 2.0, 3.0 + 2.0 * kPi}, diag(0.1, 0.2, 0.3));
  EXPECT_TRUE(est.initialized());
  EXPECT_DOUBLE_EQ(est.pose().x, 1.0);
  EXPECT_DOUBLE_EQ(est.pose().y, 2.0);
  EXPECT_NEAR(est.pose().yaw, 3.0, 1e-12);
  EXPECT_EQ(est.covariance(), diag(0.1, 0.2, 0.3));
  est.reset();
  EXPECT_FALSE(est.initialized());
}

TEST(MapOdomEstimator, PredictGrowsCovarianceAndKeepsState)
{
  MapOdomEstimatorParams p;
  p.q_xy_per_m = 2e-3;
  p.q_xy_per_s = 1e-4;
  p.q_yaw_per_rad = 3e-3;
  p.q_yaw_per_m = 5e-4;
  p.q_yaw_per_s = 7e-5;
  MapOdomEstimator est(p);
  est.predict(5.0, 1.0, 1.0);  // no-op before initialize
  EXPECT_FALSE(est.initialized());

  const Pose2 start{1.0, -2.0, 0.5};
  est.initialize(start, correlatedP());
  const Eigen::Matrix3d p0 = est.covariance();
  est.predict(10.0, -0.4, 2.0);

  Eigen::Matrix3d growth = est.covariance() - p0;
  EXPECT_NEAR(growth(0, 0), 2e-3 * 10.0 + 1e-4 * 2.0, 1e-15);
  EXPECT_NEAR(growth(1, 1), 2e-3 * 10.0 + 1e-4 * 2.0, 1e-15);
  EXPECT_NEAR(growth(2, 2), 3e-3 * 0.4 + 5e-4 * 10.0 + 7e-5 * 2.0, 1e-15);
  growth.diagonal().setZero();
  EXPECT_EQ(growth.norm(), 0.0);  // off-diagonals untouched
  EXPECT_DOUBLE_EQ(est.pose().x, start.x);
  EXPECT_DOUBLE_EQ(est.pose().y, start.y);
  EXPECT_DOUBLE_EQ(est.pose().yaw, start.yaw);
}

TEST(MapOdomEstimator, PredictIgnoresNegativeAndNonFiniteInputs)
{
  MapOdomEstimator est;
  est.initialize(Pose2{}, diag(0.1, 0.1, 0.1));
  est.predict(-3.0, std::numeric_limits<double>::quiet_NaN(), -1.0);
  EXPECT_EQ(est.covariance(), diag(0.1, 0.1, 0.1));
}

TEST(MapOdomEstimator, PredictGrowsMonotonicallyWithMotion)
{
  MapOdomEstimator est;
  est.initialize(Pose2{}, diag(0.01, 0.01, 0.01));
  double prev = est.covariance().trace();
  for (int i = 0; i < 20; ++i) {
    est.predict(0.5, 0.1, 0.1);
    EXPECT_GT(est.covariance().trace(), prev);
    prev = est.covariance().trace();
  }
}

TEST(MapOdomEstimator, EvaluateDofEqualsBasisRankAndPicksThreshold)
{
  MapOdomEstimator est;
  est.initialize(Pose2{}, diag(0.04, 0.04, 0.01));
  const Pose2 z{0.1, 0.1, 0.05};
  const Eigen::Matrix3d R = diag(0.04, 0.04, 0.01);
  Innovation i1 = est.evaluate(z, R, axes({1}));
  Innovation i2 = est.evaluate(z, R, axes({0, 1}));
  Innovation i3 = est.evaluate(z, R, axes({0, 1, 2}));
  EXPECT_EQ(i1.dof, 1);
  EXPECT_EQ(i2.dof, 2);
  EXPECT_EQ(i3.dof, 3);
  EXPECT_NEAR(i1.chi2_threshold, 10.828, 1e-3);
  EXPECT_NEAR(i2.chi2_threshold, 13.816, 1e-3);
  EXPECT_NEAR(i3.chi2_threshold, 16.266, 1e-3);
  EXPECT_TRUE(i1.valid && i2.valid && i3.valid);
}

TEST(MapOdomEstimator, EvaluateNisMatchesHandComputation)
{
  MapOdomEstimator est;
  est.initialize(Pose2{1.0, 1.0, 0.0}, diag(0.04, 0.09, 0.01));
  const Pose2 z{1.2, 0.7, 0.1};
  const Innovation in = est.evaluate(z, diag(0.04, 0.16, 0.01), axes({0, 1, 2}));
  // y = (0.2, -0.3, 0.1), S = diag(0.08, 0.25, 0.02)
  const double expected = 0.04 / 0.08 + 0.09 / 0.25 + 0.01 / 0.02;
  EXPECT_NEAR(in.nis, expected, 1e-12);
  EXPECT_NEAR(in.residual.x(), 0.2, 1e-12);
  EXPECT_NEAR(in.residual.y(), -0.3, 1e-12);
  EXPECT_NEAR(in.residual.z(), 0.1, 1e-12);
  EXPECT_TRUE(in.passed);
}

TEST(MapOdomEstimator, EvaluateIgnoresResidualInUnobservableDirections)
{
  MapOdomEstimator est;
  est.initialize(Pose2{}, diag(0.01, 0.01, 0.01));
  // x is 50 m off but only y and yaw are observable (corridor along x).
  const Pose2 z{50.0, 0.05, 0.01};
  const Eigen::Matrix3d R = diag(0.01, 0.01, 0.01);
  const Innovation sub = est.evaluate(z, R, axes({1, 2}));
  EXPECT_EQ(sub.dof, 2);
  EXPECT_NEAR(sub.nis, 0.05 * 0.05 / 0.02 + 0.01 * 0.01 / 0.02, 1e-12);
  EXPECT_TRUE(sub.passed);
  EXPECT_NEAR(sub.correction_translation, 0.05, 1e-12);  // x does not count
  // The same measurement through the full basis is a conflict.
  const Innovation full = est.evaluate(z, R, axes({0, 1, 2}));
  EXPECT_FALSE(full.passed_nis);
  EXPECT_FALSE(full.passed);
}

TEST(MapOdomEstimator, EvaluateRotatedBasisProjectsResidual)
{
  MapOdomEstimator est;
  est.initialize(Pose2{}, diag(0.01, 0.01, 0.01));
  // Observable along (1,1,0)/sqrt2; residual (0.3, 0.3, 0) is entirely in it.
  Eigen::MatrixXd b(3, 1);
  b << 1.0 / std::sqrt(2.0), 1.0 / std::sqrt(2.0), 0.0;
  const Innovation in = est.evaluate(Pose2{0.3, 0.3, 0.0}, diag(0.01, 0.01, 0.01), b);
  EXPECT_NEAR(in.nis, (0.3 * std::sqrt(2.0)) * (0.3 * std::sqrt(2.0)) / 0.02, 1e-9);
  EXPECT_NEAR(in.correction_translation, 0.3 * std::sqrt(2.0), 1e-9);
  // A residual orthogonal to the basis vanishes.
  const Innovation orth = est.evaluate(Pose2{0.3, -0.3, 0.0}, diag(0.01, 0.01, 0.01), b);
  EXPECT_NEAR(orth.nis, 0.0, 1e-12);
  EXPECT_NEAR(orth.correction_translation, 0.0, 1e-12);
}

TEST(MapOdomEstimator, EvaluateNisGateSplitsAtChi2Threshold)
{
  MapOdomEstimator est;
  est.initialize(Pose2{}, diag(0.005, 0.005, 0.005));
  const Eigen::Matrix3d R = diag(0.005, 0.005, 0.005);  // S_yy = 0.01
  const double edge = std::sqrt(chi2InverseSurvival(1, 0.001) * 0.01);
  EXPECT_TRUE(est.evaluate(Pose2{0.0, 0.999 * edge, 0.0}, R, axes({1})).passed_nis);
  EXPECT_FALSE(est.evaluate(Pose2{0.0, 1.001 * edge, 0.0}, R, axes({1})).passed_nis);
}

TEST(MapOdomEstimator, EvaluateGateFollowsConfiguredTailProbability)
{
  MapOdomEstimatorParams p;
  p.nis_tail_probability = 0.05;
  MapOdomEstimator est(p);
  est.initialize(Pose2{}, diag(0.005, 0.005, 0.005));
  const Innovation in =
    est.evaluate(Pose2{0.0, 0.0, 0.0}, diag(0.005, 0.005, 0.005), axes({0, 1}));
  EXPECT_NEAR(in.chi2_threshold, 5.991, 1e-3);
}

TEST(MapOdomEstimator, EvaluatePhysicalLimitsRejectLargeCorrections)
{
  MapOdomEstimator est;
  // Huge covariances: the NIS is tiny but the correction is physically absurd.
  est.initialize(Pose2{}, diag(100.0, 100.0, 4.0));
  const Eigen::Matrix3d R = diag(100.0, 100.0, 4.0);
  Innovation far = est.evaluate(Pose2{2.0, 0.0, 0.0}, R, axes({0, 1, 2}));
  EXPECT_TRUE(far.passed_nis);
  EXPECT_FALSE(far.passed_physical_limits);
  EXPECT_FALSE(far.passed);
  EXPECT_NEAR(far.correction_translation, 2.0, 1e-12);

  Innovation turn = est.evaluate(Pose2{0.0, 0.0, 0.5}, R, axes({0, 1, 2}));
  EXPECT_TRUE(turn.passed_nis);
  EXPECT_FALSE(turn.passed_physical_limits);
  EXPECT_NEAR(turn.correction_yaw, 0.5, 1e-12);

  Innovation near = est.evaluate(Pose2{1.4, 0.0, 0.25}, R, axes({0, 1, 2}));
  EXPECT_TRUE(near.passed_physical_limits);
  EXPECT_TRUE(near.passed);
}

TEST(MapOdomEstimator, EvaluatePhysicalLimitsUseConfiguredValues)
{
  MapOdomEstimatorParams p;
  p.max_correction_translation_m = 0.5;
  p.max_correction_yaw_rad = 0.1;
  MapOdomEstimator est(p);
  est.initialize(Pose2{}, diag(100.0, 100.0, 4.0));
  EXPECT_FALSE(est.evaluate(Pose2{0.6, 0.0, 0.0}, diag(100.0, 100.0, 4.0), axes({0})).passed);
  EXPECT_TRUE(est.evaluate(Pose2{0.4, 0.0, 0.0}, diag(100.0, 100.0, 4.0), axes({0})).passed);
  EXPECT_FALSE(est.evaluate(Pose2{0.0, 0.0, 0.11}, diag(100.0, 100.0, 4.0), axes({2})).passed);
}

TEST(MapOdomEstimator, EvaluateWrapsYawResidualAcrossPi)
{
  MapOdomEstimator est;
  est.initialize(Pose2{0.0, 0.0, 3.1}, diag(0.01, 0.01, 0.01));
  const Innovation in =
    est.evaluate(Pose2{0.0, 0.0, -3.1}, diag(0.01, 0.01, 0.01), axes({2}));
  EXPECT_NEAR(in.residual.z(), 2.0 * kPi - 6.2, 1e-12);
  EXPECT_NEAR(in.correction_yaw, 2.0 * kPi - 6.2, 1e-12);
  EXPECT_TRUE(in.passed);
  const Innovation back = est.evaluate(Pose2{0.0, 0.0, 3.1}, diag(0.01, 0.01, 0.01), axes({2}));
  EXPECT_NEAR(back.residual.z(), 0.0, 1e-12);
}

TEST(MapOdomEstimator, EvaluateRejectsUnusableInput)
{
  MapOdomEstimator est;
  const Eigen::Matrix3d R = diag(0.01, 0.01, 0.01);
  // Not initialized.
  EXPECT_FALSE(est.evaluate(Pose2{}, R, axes({0})).valid);
  est.initialize(Pose2{}, R);
  // Rank 0: weak observation, nothing to test against.
  const Innovation empty = est.evaluate(Pose2{1.0, 0.0, 0.0}, R, Eigen::MatrixXd(3, 0));
  EXPECT_FALSE(empty.valid);
  EXPECT_FALSE(empty.passed);
  EXPECT_EQ(empty.dof, 0);
  // Non-orthonormal basis.
  Eigen::MatrixXd skew(3, 1);
  skew << 1.0, 1.0, 0.0;
  EXPECT_FALSE(est.evaluate(Pose2{}, R, skew).valid);
  // Wrong shape and non-finite values.
  EXPECT_FALSE(est.evaluate(Pose2{}, R, Eigen::MatrixXd::Identity(2, 2)).valid);
  EXPECT_FALSE(est.evaluate(Pose2{std::numeric_limits<double>::quiet_NaN(), 0, 0}, R,
    axes({0})).valid);
  Eigen::Matrix3d bad_r = R;
  bad_r(0, 0) = -1.0;  // S not positive definite
  EXPECT_FALSE(est.evaluate(Pose2{}, bad_r, axes({0})).valid);
}

TEST(MapOdomEstimator, UpdateWithFullBasisIsTheTextbookKalmanFilter)
{
  MapOdomEstimator est;
  const Eigen::Matrix3d P = correlatedP();
  const Eigen::Matrix3d R = diag(0.05, 0.08, 0.02);
  est.initialize(Pose2{1.0, 2.0, 0.3}, P);
  const Pose2 z{1.1, 1.9, 0.35};
  ASSERT_TRUE(est.update(z, R, Eigen::MatrixXd::Identity(3, 3)));

  const Eigen::Matrix3d K = P * (P + R).inverse();
  const Eigen::Vector3d y(0.1, -0.1, 0.05);
  const Eigen::Vector3d x = Eigen::Vector3d(1.0, 2.0, 0.3) + K * y;
  EXPECT_NEAR(est.pose().x, x.x(), 1e-12);
  EXPECT_NEAR(est.pose().y, x.y(), 1e-12);
  EXPECT_NEAR(est.pose().yaw, x.z(), 1e-12);
  const Eigen::Matrix3d p_expected = (Eigen::Matrix3d::Identity() - K) * P;
  EXPECT_LT((est.covariance() - p_expected).norm(), 1e-12);
}

TEST(MapOdomEstimator, UpdateShrinksCovarianceAndStaysSymmetricPositive)
{
  MapOdomEstimator est;
  est.initialize(Pose2{}, correlatedP());
  const double before = est.covariance().trace();
  ASSERT_TRUE(est.update(Pose2{0.05, -0.02, 0.01}, diag(0.02, 0.02, 0.01), axes({0, 1})));
  EXPECT_LT(est.covariance().trace(), before);
  EXPECT_LT((est.covariance() - est.covariance().transpose()).norm(), 1e-15);
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(est.covariance());
  EXPECT_GT(es.eigenvalues().minCoeff(), 0.0);
}

TEST(MapOdomEstimator, UpdateLeavesUnobservableAxesExactlyUnchanged)
{
  MapOdomEstimator est;
  const Eigen::Matrix3d P = correlatedP();  // x is correlated with y and yaw
  est.initialize(Pose2{1.0, 2.0, 0.3}, P);
  ASSERT_TRUE(est.update(Pose2{9.0, 2.4, 0.5}, diag(0.05, 0.05, 0.02), axes({1, 2})));
  // x was never observed: bit-identical, even though z.x is far off and P
  // couples x to the observed directions.
  EXPECT_EQ(est.pose().x, 1.0);
  EXPECT_NE(est.pose().y, 2.0);
  EXPECT_NE(est.pose().yaw, 0.3);
  // Variance and cross terms of the unobservable direction are untouched.
  EXPECT_NEAR(est.covariance()(0, 0), P(0, 0), 1e-15);
}

TEST(MapOdomEstimator, UpdateLeavesUnobservableRotatedDirectionUnchanged)
{
  MapOdomEstimator est;
  const Eigen::Matrix3d P = correlatedP();
  est.initialize(Pose2{1.0, 2.0, 0.3}, P);
  const double s = 1.0 / std::sqrt(2.0);
  Eigen::MatrixXd b(3, 2);
  b << s, 0.0, s, 0.0, 0.0, 1.0;  // (1,1,0)/sqrt2 and yaw
  const Eigen::Vector3d perp(s, -s, 0.0);
  const Eigen::Vector3d before(1.0, 2.0, 0.3);
  ASSERT_TRUE(est.update(Pose2{3.0, 0.0, 0.4}, diag(0.05, 0.05, 0.02), b));
  const Eigen::Vector3d after(est.pose().x, est.pose().y, est.pose().yaw);
  EXPECT_NEAR(perp.dot(after - before), 0.0, 1e-12);
  EXPECT_GT((after - before).norm(), 1e-3);  // it did move along the basis
  EXPECT_NEAR(perp.dot(est.covariance() * perp), perp.dot(P * perp), 1e-12);
}

TEST(MapOdomEstimator, UpdatePullsTowardMeasurementByKalmanWeight)
{
  MapOdomEstimator est;
  est.initialize(Pose2{0.0, 0.0, 0.0}, diag(0.3, 0.3, 0.3));
  ASSERT_TRUE(est.update(Pose2{0.0, 1.0, 0.0}, diag(0.1, 0.1, 0.1), axes({1})));
  EXPECT_NEAR(est.pose().y, 0.75, 1e-12);  // K = 0.3 / 0.4
  EXPECT_NEAR(est.covariance()(1, 1), 0.3 * 0.1 / 0.4, 1e-12);
  EXPECT_EQ(est.pose().x, 0.0);
}

TEST(MapOdomEstimator, UpdateWrapsYawAcrossPi)
{
  MapOdomEstimator est;
  est.initialize(Pose2{0.0, 0.0, 3.05}, diag(0.3, 0.3, 0.3));
  ASSERT_TRUE(est.update(Pose2{0.0, 0.0, -3.05}, diag(0.1, 0.1, 0.1), axes({2})));
  // y = 2*pi - 6.1, K = 0.75: 3.05 + 0.75 * y crosses +pi and wraps.
  const double raw = 3.05 + 0.75 * (2.0 * kPi - 6.1);
  EXPECT_GT(raw, kPi);
  EXPECT_NEAR(est.pose().yaw, raw - 2.0 * kPi, 1e-12);
  EXPECT_LE(std::abs(est.pose().yaw), kPi);
}

TEST(MapOdomEstimator, UpdateRejectsUnusableInputsWithoutChangingState)
{
  MapOdomEstimator est;
  const Eigen::Matrix3d R = diag(0.05, 0.05, 0.05);
  EXPECT_FALSE(est.update(Pose2{}, R, axes({0})));  // not initialized
  est.initialize(Pose2{1.0, 2.0, 0.3}, correlatedP());
  const Eigen::Matrix3d p0 = est.covariance();
  EXPECT_FALSE(est.update(Pose2{5.0, 5.0, 0.0}, R, Eigen::MatrixXd(3, 0)));
  Eigen::MatrixXd skew(3, 1);
  skew << 1.0, 1.0, 0.0;
  EXPECT_FALSE(est.update(Pose2{5.0, 5.0, 0.0}, R, skew));
  EXPECT_FALSE(est.update(Pose2{std::numeric_limits<double>::infinity(), 0.0, 0.0}, R, axes({0})));
  EXPECT_EQ(est.pose().x, 1.0);
  EXPECT_EQ(est.pose().y, 2.0);
  EXPECT_EQ(est.pose().yaw, 0.3);
  EXPECT_EQ(est.covariance(), p0);
}

TEST(MapOdomEstimator, RepeatedConsistentUpdatesConverge)
{
  MapOdomEstimator est;
  est.initialize(Pose2{0.0, 0.0, 0.0}, diag(1.0, 1.0, 0.5));
  for (int i = 0; i < 50; ++i) {
    est.predict(0.1, 0.01, 0.1);
    ASSERT_TRUE(est.update(Pose2{0.3, -0.2, 0.1}, diag(0.04, 0.04, 0.01), axes({0, 1, 2})));
  }
  EXPECT_NEAR(est.pose().x, 0.3, 1e-2);
  EXPECT_NEAR(est.pose().y, -0.2, 1e-2);
  EXPECT_NEAR(est.pose().yaw, 0.1, 1e-2);
  EXPECT_LT(est.covariance().trace(), 0.1);
}

TEST(MapOdomEstimator, TrackingStepGateAllowsSmallUpdatesImmediately)
{
  MapOdomEstimatorParams p;
  p.max_tracking_step_translation_m = 0.25;
  p.max_tracking_step_yaw_rad = 0.20;
  p.tracking_jump_confirm_count = 2;
  MapOdomEstimator est(p);
  est.initialize(Pose2{0.0, 0.0, 0.0}, diag(0.1, 0.1, 0.05));

  const Pose2 z{0.20, 0.0, 0.15};
  const Eigen::Matrix3d R = diag(0.02, 0.02, 0.01);
  const Eigen::MatrixXd B = axes({0, 1, 2});
  const Innovation in = est.evaluate(z, R, B);
  ASSERT_TRUE(in.passed);

  const TrackingStepResult step = est.checkTrackingStep(z, R, B, in);
  EXPECT_TRUE(step.allowed);
  EXPECT_FALSE(step.jump_pending);
  EXPECT_EQ(est.pendingTrackingJumpConfirmations(), 0);
}

TEST(MapOdomEstimator, TrackingStepGateRejectsSingleJumpAndConfirmsConsecutiveAgreement)
{
  MapOdomEstimatorParams p;
  p.max_tracking_step_translation_m = 0.25;
  p.max_tracking_step_yaw_rad = 0.20;
  p.tracking_jump_confirm_count = 2;
  MapOdomEstimator est(p);
  est.initialize(Pose2{0.0, 0.0, 0.0}, diag(0.5, 0.5, 0.2));

  const Eigen::Matrix3d R = diag(0.05, 0.05, 0.02);
  const Eigen::MatrixXd B = axes({0, 1, 2});

  // 1st scan jumps +0.40 m (> 0.25 m): held pending, state untouched.
  const Pose2 jump_a{0.40, 0.0, 0.0};
  const Innovation in_a = est.evaluate(jump_a, R, B);
  ASSERT_TRUE(in_a.passed);
  const TrackingStepResult s1 = est.checkTrackingStep(jump_a, R, B, in_a);
  EXPECT_FALSE(s1.allowed);
  EXPECT_TRUE(s1.jump_pending);
  EXPECT_EQ(s1.confirmations, 1);

  // Conflicting jump (-0.40 m): resets confirmation back to 1, still rejected.
  const Pose2 jump_b{-0.40, 0.0, 0.0};
  const Innovation in_b = est.evaluate(jump_b, R, B);
  ASSERT_TRUE(in_b.passed);
  const TrackingStepResult s2 = est.checkTrackingStep(jump_b, R, B, in_b);
  EXPECT_FALSE(s2.allowed);
  EXPECT_TRUE(s2.jump_pending);
  EXPECT_EQ(s2.confirmations, 1);

  // 2nd consecutive agreeing scan around -0.40 m: confirmed and allowed!
  const Pose2 jump_b2{-0.38, 0.02, 0.0};
  const Innovation in_b2 = est.evaluate(jump_b2, R, B);
  ASSERT_TRUE(in_b2.passed);
  const TrackingStepResult s3 = est.checkTrackingStep(jump_b2, R, B, in_b2);
  EXPECT_TRUE(s3.allowed);
  EXPECT_EQ(s3.confirmations, 2);
  EXPECT_EQ(est.pendingTrackingJumpConfirmations(), 0);
  ASSERT_TRUE(est.update(jump_b2, R, B));
  EXPECT_LT(est.pose().x, -0.30);
}

}  // namespace
}  // namespace small_gicp_relocalization
