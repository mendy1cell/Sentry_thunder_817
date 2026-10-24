// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "small_gicp_relocalization/observability.hpp"
#include "small_gicp_relocalization/pose2.hpp"

namespace small_gicp_relocalization
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr int kRx = 0, kRy = 1, kRz = 2, kTx = 3, kTy = 4, kTz = 5;

using Matrix6d = Eigen::Matrix<double, 6, 6>;

// Diagonal Hessian with the usual RestrictDoFFactor weight on rx, ry, tz.
Matrix6d diagonalH(double tx, double ty, double rz, bool masked = true)
{
  Matrix6d h = Matrix6d::Zero();
  h(kRx, kRx) = 1e3;
  h(kRy, kRy) = 1e3;
  h(kRz, kRz) = rz;
  h(kTx, kTx) = tx;
  h(kTy, kTy) = ty;
  h(kTz, kTz) = 1e3;
  if (masked) {
    h(kRx, kRx) += 1e9;
    h(kRy, kRy) += 1e9;
    h(kTz, kTz) += 1e9;
  }
  return h;
}

ObservabilityParams unitScaleParams()
{
  ObservabilityParams p;
  p.information_scale = 1.0;
  return p;
}

// True when `column` is +-axis.
bool isAxis(const Eigen::VectorXd & column, const Eigen::Vector3d & axis)
{
  return std::abs(std::abs(column.dot(axis)) - 1.0) < 1e-9;
}

TEST(Observability, InformationInMapFrameMatchesGeometry)
{
  // Random-ish positive definite odom-frame block (tx, ty, rz).
  Matrix6d h = Matrix6d::Zero();
  Eigen::Matrix3d a;
  a << 3.0, 0.5, -0.2, 0.1, 2.0, 0.4, -0.3, 0.2, 1.5;
  const Eigen::Matrix3d spd = 1e3 * (a * a.transpose());
  const int idx[3] = {kTx, kTy, kRz};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      h(idx[i], idx[j]) = spd(i, j);
    }
  }
  const Pose2 pose{4.0, -1.0, 0.9};
  const Eigen::Isometry3d t_map_odom = toIsometry(pose);
  const ObservabilityResult r = computeObservability(h, t_map_odom, unitScaleParams());
  ASSERT_TRUE(r.valid);

  // A right perturbation T * Exp(delta) moves the map-frame pose by J * delta.
  const Eigen::Vector3d delta(2e-4, -1e-4, 3e-4);  // tx, ty, rz in the odom frame
  Eigen::Isometry3d dt = Eigen::Isometry3d::Identity();
  dt.translation() << delta.x(), delta.y(), 0.0;
  dt.linear() = Eigen::AngleAxisd(delta.z(), Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Pose2 moved = fromIsometry(t_map_odom * dt);
  const Eigen::Vector3d m(moved.x - pose.x, moved.y - pose.y, wrapAngle(moved.yaw - pose.yaw));

  // The quadratic form is invariant: delta^T H_odom delta == m^T H_map m.
  EXPECT_NEAR(delta.dot(spd * delta), m.dot(r.information * m), 1e-6 * delta.dot(spd * delta));
  // And the matrix is J H J^T.
  Eigen::Matrix3d J = Eigen::Matrix3d::Identity();
  J.topLeftCorner<2, 2>() << std::cos(0.9), -std::sin(0.9), std::sin(0.9), std::cos(0.9);
  EXPECT_LT((r.information - J * spd * J.transpose()).norm(), 1e-6 * spd.norm());
  EXPECT_NEAR(m.x(), (J * delta).x(), 1e-7);
  EXPECT_NEAR(m.y(), (J * delta).y(), 1e-7);
}

TEST(Observability, TangentOrderPicksTxTyRz)
{
  // Distinct values per DoF verify the (tx, ty, rz) -> (x, y, yaw) reorder.
  Matrix6d h = Matrix6d::Zero();
  h(kTx, kTx) = 11.0;
  h(kTy, kTy) = 22.0;
  h(kRz, kRz) = 33.0;
  h(kRx, kRx) = 44.0;
  h(kRy, kRy) = 55.0;
  h(kTz, kTz) = 66.0;
  h(kTx, kRz) = h(kRz, kTx) = 5.0;
  const ObservabilityResult r =
    computeObservability(h, Eigen::Isometry3d::Identity(), unitScaleParams());
  EXPECT_DOUBLE_EQ(r.information(0, 0), 11.0);
  EXPECT_DOUBLE_EQ(r.information(1, 1), 22.0);
  EXPECT_DOUBLE_EQ(r.information(2, 2), 33.0);
  EXPECT_DOUBLE_EQ(r.information(0, 2), 5.0);
  EXPECT_DOUBLE_EQ(r.information(2, 0), 5.0);
}

TEST(Observability, CorridorAlongMapXIsDegenerateInX)
{
  // Corridor along x: walls constrain y and yaw, nothing constrains x.
  const ObservabilityResult r =
    computeObservability(diagonalH(1.0, 1e5, 1e4), toIsometry(Pose2{1.0, 2.0, 0.0}));
  ASSERT_TRUE(r.valid);
  EXPECT_EQ(r.translation_rank, 1);
  EXPECT_TRUE(r.yaw_observable);
  EXPECT_EQ(r.rank, 2);
  EXPECT_FALSE(r.full_rank);
  ASSERT_EQ(r.basis.cols(), 2);
  EXPECT_TRUE(isAxis(r.basis.col(0), Eigen::Vector3d::UnitY()));
  EXPECT_TRUE(isAxis(r.basis.col(1), Eigen::Vector3d::UnitZ()));
  // The degenerate x direction is not in the basis.
  EXPECT_NEAR(r.basis.row(0).norm(), 0.0, 1e-9);
  EXPECT_GT(r.translation_condition, 1e3);
  // The covariance is large in x only.
  EXPECT_GT(r.covariance(0, 0), 100.0 * r.covariance(1, 1));
}

TEST(Observability, CorridorAlongOdomXRotatesIntoMapY)
{
  // Same odom-frame corridor but map->odom yawed by 90 deg: the odom x axis is
  // the map y axis, so y is the degenerate map direction.
  const ObservabilityResult r =
    computeObservability(diagonalH(1.0, 1e5, 1e4), toIsometry(Pose2{0.0, 0.0, kPi / 2.0}));
  ASSERT_TRUE(r.valid);
  EXPECT_EQ(r.rank, 2);
  ASSERT_EQ(r.basis.cols(), 2);
  EXPECT_TRUE(isAxis(r.basis.col(0), Eigen::Vector3d::UnitX()));
  EXPECT_TRUE(isAxis(r.basis.col(1), Eigen::Vector3d::UnitZ()));
  EXPECT_GT(r.covariance(1, 1), 100.0 * r.covariance(0, 0));
}

TEST(Observability, DiagonalCorridorGivesRotatedEigenvector)
{
  // Odom-frame corridor along x with map->odom yaw 30 deg: the one observable
  // translation direction is the odom y axis in the map frame.
  const double yaw = kPi / 6.0;
  const ObservabilityResult r =
    computeObservability(diagonalH(0.0, 1e5, 1e4), toIsometry(Pose2{0.0, 0.0, yaw}));
  ASSERT_EQ(r.basis.cols(), 2);
  const Eigen::Vector3d expected(-std::sin(yaw), std::cos(yaw), 0.0);
  EXPECT_TRUE(isAxis(r.basis.col(0), expected));
}

TEST(Observability, FullRankHasOrthonormalBasis)
{
  const ObservabilityResult r =
    computeObservability(diagonalH(1e5, 2e5, 1e5), toIsometry(Pose2{0.0, 0.0, 0.4}));
  EXPECT_EQ(r.rank, 3);
  EXPECT_TRUE(r.full_rank);
  EXPECT_EQ(r.translation_rank, 2);
  ASSERT_EQ(r.basis.cols(), 3);
  EXPECT_LT((r.basis.transpose() * r.basis - Eigen::Matrix3d::Identity()).norm(), 1e-9);
  EXPECT_TRUE(std::isfinite(r.translation_condition));
  EXPECT_TRUE(std::isfinite(r.information_condition));
}

TEST(Observability, NothingObservableGivesRankZero)
{
  const ObservabilityResult r =
    computeObservability(diagonalH(0.1, 0.1, 0.1), Eigen::Isometry3d::Identity());
  ASSERT_TRUE(r.valid);
  EXPECT_EQ(r.rank, 0);
  EXPECT_FALSE(r.full_rank);
  EXPECT_EQ(r.basis.rows(), 3);
  EXPECT_EQ(r.basis.cols(), 0);
  // Very uncertain but finite (information 0.01 plus the weak prior).
  const ObservabilityParams p;
  EXPECT_GT(r.covariance(0, 0), 50.0);
  EXPECT_LE(r.covariance(0, 0), p.max_sigma_xy * p.max_sigma_xy);
  EXPECT_TRUE(r.covariance.allFinite());
}

TEST(Observability, ThresholdsAreInclusiveAndSeparate)
{
  ObservabilityParams p = unitScaleParams();
  p.translation_information_threshold = 100.0;
  p.yaw_information_threshold = 400.0;
  // tx = 100 passes (>=), ty = 99 fails, yaw = 399 fails.
  ObservabilityResult r =
    computeObservability(diagonalH(100.0, 99.0, 399.0), Eigen::Isometry3d::Identity(), p);
  EXPECT_EQ(r.translation_rank, 1);
  EXPECT_FALSE(r.yaw_observable);
  EXPECT_TRUE(isAxis(r.basis.col(0), Eigen::Vector3d::UnitX()));
  r = computeObservability(diagonalH(100.0, 99.0, 400.0), Eigen::Isometry3d::Identity(), p);
  EXPECT_TRUE(r.yaw_observable);
  EXPECT_EQ(r.rank, 2);
}

TEST(Observability, SchurComplementDetectsTranslationYawCoupling)
{
  // y and yaw are strongly coupled: each has a large diagonal entry, but only
  // their sum is constrained. Neither is observable on its own.
  Matrix6d h = diagonalH(1e4, 1e4, 1e4 + 50.0);
  h(kTy, kRz) = h(kRz, kTy) = 1e4;
  const ObservabilityResult r =
    computeObservability(h, Eigen::Isometry3d::Identity(), unitScaleParams());
  EXPECT_EQ(r.rank, 1);
  ASSERT_EQ(r.basis.cols(), 1);
  EXPECT_TRUE(isAxis(r.basis.col(0), Eigen::Vector3d::UnitX()));
  EXPECT_NEAR(r.translation_eigenvalues(1), 1e4 - 1e8 / (1e4 + 50.0), 1e-6);
  EXPECT_NEAR(r.yaw_information, 1e4 + 50.0 - 1e8 / 1e4, 1e-6);
}

TEST(Observability, InformationScaleAffectsCovarianceAndRank)
{
  ObservabilityParams strong = unitScaleParams();
  ObservabilityParams weak = strong;
  weak.information_scale = 0.01;
  const Matrix6d h = diagonalH(5e3, 5e3, 5e3);
  const ObservabilityResult a = computeObservability(h, Eigen::Isometry3d::Identity(), strong);
  const ObservabilityResult b = computeObservability(h, Eigen::Isometry3d::Identity(), weak);
  EXPECT_EQ(a.rank, 3);
  EXPECT_EQ(b.rank, 0);  // 5e3 * 0.01 = 50 < 100
  EXPECT_NEAR(b.information(0, 0), 50.0, 1e-9);
  EXPECT_GT(b.covariance(0, 0), a.covariance(0, 0));
}

TEST(Observability, NoiseFloorClampsOverconfidentCovariance)
{
  const ObservabilityParams p = unitScaleParams();
  const ObservabilityResult r =
    computeObservability(diagonalH(1e12, 1e12, 1e12), toIsometry(Pose2{0, 0, 0.7}), p);
  EXPECT_NEAR(r.covariance(0, 0), p.min_sigma_xy * p.min_sigma_xy, 1e-12);
  EXPECT_NEAR(r.covariance(1, 1), p.min_sigma_xy * p.min_sigma_xy, 1e-12);
  EXPECT_NEAR(r.covariance(2, 2), p.min_sigma_yaw * p.min_sigma_yaw, 1e-12);
  EXPECT_NEAR(r.covariance(0, 1), 0.0, 1e-12);
}

TEST(Observability, NoiseFloorIsAnisotropicAndLeavesLooseDirectionsAlone)
{
  const ObservabilityParams p = unitScaleParams();
  // Tight xy (sigma 1e-4 m < floor), loose yaw (sigma 0.1 rad > floor).
  const ObservabilityResult r =
    computeObservability(diagonalH(1e8, 1e8, 100.0), Eigen::Isometry3d::Identity(), p);
  EXPECT_NEAR(r.covariance(0, 0), p.min_sigma_xy * p.min_sigma_xy, 1e-9);
  EXPECT_NEAR(r.covariance(2, 2), 1.0 / (100.0 + 1.0 / (p.max_sigma_yaw * p.max_sigma_yaw)), 1e-6);
}

TEST(Observability, CovarianceIsAlwaysAboveFloorInLoewnerOrder)
{
  const ObservabilityParams p = unitScaleParams();
  Eigen::Matrix3d floor = Eigen::Matrix3d::Zero();
  floor.diagonal() << p.min_sigma_xy * p.min_sigma_xy, p.min_sigma_xy * p.min_sigma_xy,
    p.min_sigma_yaw * p.min_sigma_yaw;
  for (double yaw = -3.0; yaw <= 3.0; yaw += 1.0) {
    for (double scale : {1e-2, 1.0, 1e3, 1e8}) {
      Matrix6d h = diagonalH(2.0 * scale, 50.0 * scale, 30.0 * scale);
      h(kTx, kRz) = h(kRz, kTx) = 0.3 * scale;
      h(kTy, kRz) = h(kRz, kTy) = -0.9 * scale;
      const ObservabilityResult r = computeObservability(h, toIsometry(Pose2{0, 0, yaw}), p);
      const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(r.covariance - floor);
      EXPECT_GE(es.eigenvalues().minCoeff(), -1e-12) << "yaw " << yaw << " scale " << scale;
      EXPECT_LT((r.covariance - r.covariance.transpose()).norm(), 1e-15);
    }
  }
}

TEST(Observability, MaskedDiagonalIsRemovedFromTheExtractedBlock)
{
  Matrix6d h = diagonalH(1e4, 1e4, 1e4);
  h(kRz, kRz) += 1e9;  // yaw masked by a restrict factor
  ObservabilityParams p = unitScaleParams();
  EXPECT_NEAR(computeObservability(h, Eigen::Isometry3d::Identity(), p).yaw_information, 1e4, 1e-5);
  p.restrict_dof_weight = 0.0;
  EXPECT_GT(computeObservability(h, Eigen::Isometry3d::Identity(), p).yaw_information, 1e8);
}

TEST(Observability, MaskedRollPitchAndZDoNotChangeTheResult)
{
  const ObservabilityParams p = unitScaleParams();
  const ObservabilityResult a =
    computeObservability(diagonalH(1e4, 2e4, 3e4, true), Eigen::Isometry3d::Identity(), p);
  const ObservabilityResult b =
    computeObservability(diagonalH(1e4, 2e4, 3e4, false), Eigen::Isometry3d::Identity(), p);
  EXPECT_EQ((a.information - b.information).norm(), 0.0);
  EXPECT_EQ(a.rank, b.rank);
}

TEST(Observability, DegenerateConditionNumberIsInfinite)
{
  const ObservabilityResult r =
    computeObservability(diagonalH(0.0, 1e5, 1e4), Eigen::Isometry3d::Identity(), unitScaleParams());
  EXPECT_TRUE(std::isinf(r.translation_condition));
  EXPECT_TRUE(std::isinf(r.information_condition));
}

TEST(Observability, NonFiniteInputIsInvalidAndSafe)
{
  Matrix6d h = diagonalH(1e4, 1e4, 1e4);
  h(kTx, kTx) = std::numeric_limits<double>::quiet_NaN();
  const ObservabilityParams p;
  const ObservabilityResult r = computeObservability(h, Eigen::Isometry3d::Identity(), p);
  EXPECT_FALSE(r.valid);
  EXPECT_EQ(r.rank, 0);
  EXPECT_FALSE(r.full_rank);
  EXPECT_EQ(r.basis.cols(), 0);
  EXPECT_DOUBLE_EQ(r.covariance(0, 0), p.max_sigma_xy * p.max_sigma_xy);
  EXPECT_TRUE(r.covariance.allFinite());
}

}  // namespace
}  // namespace small_gicp_relocalization
