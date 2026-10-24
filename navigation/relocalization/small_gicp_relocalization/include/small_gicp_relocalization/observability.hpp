// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#ifndef SMALL_GICP_RELOCALIZATION__OBSERVABILITY_HPP_
#define SMALL_GICP_RELOCALIZATION__OBSERVABILITY_HPP_

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace small_gicp_relocalization
{

struct ObservabilityParams
{
  // GICP's Hessian treats every correspondence as independent, which makes it
  // overconfident. The 3x3 information is multiplied by this factor (< 1
  // shrinks it) before the covariance and the degeneracy thresholds are
  // derived. Needs calibration against a bag; 0.1 is a conservative start.
  double information_scale = 0.1;

  // Noise floor on the final covariance: C >= diag(min_sigma_xy^2,
  // min_sigma_xy^2, min_sigma_yaw^2) in the Loewner sense.
  double min_sigma_xy = 0.02;    // [m]
  double min_sigma_yaw = 0.005;  // [rad], about 0.3 deg

  // Weak prior information 1/max_sigma^2 added on the diagonal before
  // inversion so that the covariance of unobserved directions stays finite
  // (about max_sigma^2 there). The prior is not used for the rank test.
  double max_sigma_xy = 50.0;   // [m]
  double max_sigma_yaw = 3.14;  // [rad]

  // A direction is observable when the (scaled) information along it is at
  // least this much. Translation is tested on the eigenvalues of the 2x2 Schur
  // complement, yaw on the scalar Schur complement.
  double translation_information_threshold = 100.0;  // [1/m^2]
  double yaw_information_threshold = 100.0;          // [1/rad^2]

  // Weight that RestrictDoFFactor adds on the diagonal of masked DoFs. A
  // diagonal entry of the extracted (tx, ty, rz) block that is >= this value
  // is reduced by it, so a masked DoF does not look falsely observable. The
  // usual 3-DoF setup masks rx, ry and tz, which are not part of the block and
  // are ignored either way. 0 disables the correction.
  double restrict_dof_weight = 1e9;
};

struct ObservabilityResult
{
  // false when the inputs were non-finite; the rest is then a safe fallback
  // (rank 0, covariance diag(max_sigma^2)).
  bool valid = false;

  // Scaled information in the map frame, ordered (x, y, yaw). Without the
  // prior and without the noise floor.
  Eigen::Matrix3d information = Eigen::Matrix3d::Zero();
  // Covariance in the map frame, ordered (x, y, yaw), with prior and floor.
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Identity();

  // Eigen decomposition of the 2x2 translation Schur complement, eigenvalues
  // in descending order, eigenvectors as columns (map-frame x, y).
  Eigen::Vector2d translation_eigenvalues = Eigen::Vector2d::Zero();
  Eigen::Matrix2d translation_eigenvectors = Eigen::Matrix2d::Identity();
  // Scalar Schur complement of yaw [1/rad^2].
  double yaw_information = 0.0;

  int translation_rank = 0;  // 0..2
  bool yaw_observable = false;
  int rank = 0;              // translation_rank + yaw_observable, 0..3
  bool full_rank = false;    // rank == 3

  // Orthonormal basis (3 x rank) of the observable directions in (x, y, yaw)
  // space: the passing translation eigenvectors (strongest first) followed by
  // the yaw axis if it passes. 3 x 0 when nothing is observable.
  Eigen::MatrixXd basis = Eigen::MatrixXd(3, 0);

  // lambda_max / lambda_min of the translation Schur complement and of the
  // full 3x3 information. +inf when lambda_min <= 0.
  double translation_condition = 0.0;
  double information_condition = 0.0;
};

// Observability and covariance of a GICP result.
//
// `H` is the 6x6 Hessian of small_gicp's RegistrationResult. Tangent order is
// (rx, ry, rz, tx, ty, tz) and the update is a right perturbation,
// T_map_odom <- T_map_odom * exp(delta), so delta is expressed in the ODOM
// frame. Only the (tx, ty, rz) sub-block is used, which is the information of
// the 3-DoF problem with rx, ry, tz held fixed (that is what masking them with
// RestrictDoFFactor does).
//
// Derivation. With R = Rz(yaw) of map->odom, a perturbation delta changes the
// map-frame pose by m = (dx, dy, dyaw) = J * (tx, ty, rz) with
// J = blockdiag(R2(yaw), 1), because p_new = p + R * t and
// R_new = R * Exp(rz * e_z). The cost 0.5 * d^T H d becomes
// 0.5 * m^T (J^-T H J^-1) m, and J is orthogonal, so J^-T = J and
// H_map = J * H_sub * J^T.
//
// Pipeline: H_sub -> reorder -> (undo masking) -> rotate into the map frame ->
// scale by information_scale = I. Rank test: Schur complements of I,
//   I_t|yaw = I_tt - I_t,yaw * I_yaw,yaw^-1 * I_yaw,t   (2x2 eigen-decomposed)
//   I_yaw|t = I_yaw,yaw - I_yaw,t * I_tt^-1 * I_t,yaw   (scalar)
// (pseudo-inverses where a block is singular). Covariance: C = (I + P0)^-1
// with P0 = diag(1/max_sigma^2), then the noise floor. The floor is applied by
// whitening with D = diag(min_sigma): eigenvalues of D^-1 C D^-1 are clamped
// to >= 1 and the result mapped back, so C - D^2 = D (C_w - 1) D is positive
// semi-definite.
ObservabilityResult computeObservability(
  const Eigen::Matrix<double, 6, 6> & H, const Eigen::Isometry3d & map_to_odom,
  const ObservabilityParams & params = ObservabilityParams());

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__OBSERVABILITY_HPP_
