// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include "small_gicp_relocalization/observability.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "small_gicp_relocalization/pose2.hpp"

namespace small_gicp_relocalization
{

namespace
{

// Pseudo-inverse of a symmetric 2x2 matrix (eigenvalues <= eps are dropped).
Eigen::Matrix2d pseudoInverse2(const Eigen::Matrix2d & m, double eps)
{
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(m);
  Eigen::Vector2d inv = Eigen::Vector2d::Zero();
  for (int i = 0; i < 2; ++i) {
    const double l = es.eigenvalues()(i);
    inv(i) = l > eps ? 1.0 / l : 0.0;
  }
  return es.eigenvectors() * inv.asDiagonal() * es.eigenvectors().transpose();
}

double conditionNumber(double lambda_max, double lambda_min)
{
  if (!(lambda_min > 0.0)) {
    return std::numeric_limits<double>::infinity();
  }
  return lambda_max / lambda_min;
}

Eigen::Matrix3d fallbackCovariance(const ObservabilityParams & p)
{
  Eigen::Matrix3d c = Eigen::Matrix3d::Zero();
  c.diagonal() << p.max_sigma_xy * p.max_sigma_xy, p.max_sigma_xy * p.max_sigma_xy,
    p.max_sigma_yaw * p.max_sigma_yaw;
  return c;
}

}  // namespace

ObservabilityResult computeObservability(
  const Eigen::Matrix<double, 6, 6> & H, const Eigen::Isometry3d & map_to_odom,
  const ObservabilityParams & params)
{
  ObservabilityResult out;
  out.covariance = fallbackCovariance(params);
  out.translation_condition = std::numeric_limits<double>::infinity();
  out.information_condition = std::numeric_limits<double>::infinity();

  if (!H.allFinite() || !map_to_odom.matrix().allFinite()) {
    return out;
  }

  // Sub-block in (x, y, yaw) order = tangent indices (tx, ty, rz) = (3, 4, 2).
  const int idx[3] = {3, 4, 2};
  Eigen::Matrix3d h_odom;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      h_odom(i, j) = H(idx[i], idx[j]);
    }
  }
  h_odom = 0.5 * (h_odom + h_odom.transpose());
  if (params.restrict_dof_weight > 0.0) {
    for (int i = 0; i < 3; ++i) {
      if (h_odom(i, i) >= params.restrict_dof_weight) {
        h_odom(i, i) -= params.restrict_dof_weight;
      }
    }
  }

  // Rotate the translation part into the map frame: H_map = J H J^T.
  const double yaw = yawOf(map_to_odom);
  Eigen::Matrix3d J = Eigen::Matrix3d::Identity();
  J.topLeftCorner<2, 2>() << std::cos(yaw), -std::sin(yaw), std::sin(yaw), std::cos(yaw);
  Eigen::Matrix3d info = params.information_scale * (J * h_odom * J.transpose());
  info = 0.5 * (info + info.transpose());
  out.information = info;

  // Schur complements.
  const double eps = 1e-12 * info.trace();
  const Eigen::Matrix2d i_tt = info.topLeftCorner<2, 2>();
  const Eigen::Vector2d i_ty = info.topRightCorner<2, 1>();
  const double i_yy = info(2, 2);

  const double yy_inv = i_yy > eps ? 1.0 / i_yy : 0.0;
  Eigen::Matrix2d schur_t = i_tt - yy_inv * (i_ty * i_ty.transpose());
  schur_t = 0.5 * (schur_t + schur_t.transpose());
  out.yaw_information = i_yy - i_ty.dot(pseudoInverse2(i_tt, eps) * i_ty);

  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(schur_t);
  // Eigen returns ascending order; store descending.
  out.translation_eigenvalues << es.eigenvalues()(1), es.eigenvalues()(0);
  out.translation_eigenvectors.col(0) = es.eigenvectors().col(1);
  out.translation_eigenvectors.col(1) = es.eigenvectors().col(0);

  std::vector<Eigen::Vector3d> columns;
  for (int i = 0; i < 2; ++i) {
    if (out.translation_eigenvalues(i) >= params.translation_information_threshold) {
      columns.emplace_back(
        out.translation_eigenvectors(0, i), out.translation_eigenvectors(1, i), 0.0);
    }
  }
  out.translation_rank = static_cast<int>(columns.size());
  out.yaw_observable = out.yaw_information >= params.yaw_information_threshold;
  if (out.yaw_observable) {
    columns.emplace_back(0.0, 0.0, 1.0);
  }
  out.rank = static_cast<int>(columns.size());
  out.full_rank = out.rank == 3;
  out.basis = Eigen::MatrixXd(3, out.rank);
  for (int i = 0; i < out.rank; ++i) {
    out.basis.col(i) = columns[static_cast<std::size_t>(i)];
  }

  out.translation_condition =
    conditionNumber(out.translation_eigenvalues(0), out.translation_eigenvalues(1));
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es3(info);
  out.information_condition =
    conditionNumber(es3.eigenvalues()(2), es3.eigenvalues()(0));

  // Covariance: C = (I + P0)^-1, then the noise floor by whitening.
  Eigen::Matrix3d prior = Eigen::Matrix3d::Zero();
  prior.diagonal() << 1.0 / (params.max_sigma_xy * params.max_sigma_xy),
    1.0 / (params.max_sigma_xy * params.max_sigma_xy),
    1.0 / (params.max_sigma_yaw * params.max_sigma_yaw);
  const Eigen::Vector3d d(params.min_sigma_xy, params.min_sigma_xy, params.min_sigma_yaw);
  const Eigen::Matrix3d info_w = d.asDiagonal() * (info + prior) * d.asDiagonal();
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> esw(0.5 * (info_w + info_w.transpose()));
  Eigen::Vector3d inv_clamped;
  for (int i = 0; i < 3; ++i) {
    // covariance eigenvalue 1/l must be >= 1  <=>  l <= 1 (and l > 0).
    const double l = std::clamp(esw.eigenvalues()(i), 1e-12, 1.0);
    inv_clamped(i) = 1.0 / l;
  }
  const Eigen::Matrix3d cov_w =
    esw.eigenvectors() * inv_clamped.asDiagonal() * esw.eigenvectors().transpose();
  Eigen::Matrix3d cov = d.asDiagonal() * cov_w * d.asDiagonal();
  out.covariance = 0.5 * (cov + cov.transpose());

  out.valid = true;
  return out;
}

}  // namespace small_gicp_relocalization
