// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.
// Modified 2026 Thunder Team

#include "small_gicp_relocalization/map_odom_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace small_gicp_relocalization
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

double nonNegative(double v)
{
  return std::isfinite(v) ? std::max(0.0, v) : 0.0;
}

// True when `basis` is 3 x k, k in 1..3, finite and has orthonormal columns.
bool validBasis(const Eigen::MatrixXd & basis)
{
  if (basis.rows() != 3 || basis.cols() < 1 || basis.cols() > 3 || !basis.allFinite()) {
    return false;
  }
  const Eigen::MatrixXd gram = basis.transpose() * basis;
  return (gram - Eigen::MatrixXd::Identity(basis.cols(), basis.cols())).cwiseAbs().maxCoeff() <
         1e-6;
}

Eigen::Vector3d residualOf(const Pose2 & z, const Pose2 & x)
{
  return Eigen::Vector3d(z.x - x.x, z.y - x.y, wrapAngle(z.yaw - x.yaw));
}

}  // namespace

double chi2Survival(int dof, double x)
{
  if (dof < 1 || dof > 3) {
    throw std::invalid_argument("chi2Survival supports dof 1..3");
  }
  if (!(x > 0.0)) {
    return 1.0;
  }
  switch (dof) {
    case 1:
      return std::erfc(std::sqrt(0.5 * x));
    case 2:
      return std::exp(-0.5 * x);
    default:
      return std::erfc(std::sqrt(0.5 * x)) + std::sqrt(2.0 * x / kPi) * std::exp(-0.5 * x);
  }
}

double chi2InverseSurvival(int dof, double tail_probability)
{
  if (dof < 1 || dof > 3) {
    throw std::invalid_argument("chi2InverseSurvival supports dof 1..3");
  }
  if (!(tail_probability > 0.0 && tail_probability < 1.0)) {
    throw std::invalid_argument("tail probability must be in (0, 1)");
  }
  double lo = 0.0;
  double hi = 1.0;
  while (chi2Survival(dof, hi) > tail_probability) {
    lo = hi;
    hi *= 2.0;
  }
  for (int i = 0; i < 200; ++i) {
    const double mid = 0.5 * (lo + hi);
    if (chi2Survival(dof, mid) > tail_probability) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  return 0.5 * (lo + hi);
}

MapOdomEstimator::MapOdomEstimator(const MapOdomEstimatorParams & params)
: params_(params)
{
  params_.tracking_jump_confirm_count = std::max(1, params_.tracking_jump_confirm_count);
  for (int dof = 1; dof <= 3; ++dof) {
    chi2_threshold_[dof - 1] = chi2InverseSurvival(dof, params_.nis_tail_probability);
  }
}

void MapOdomEstimator::reset()
{
  initialized_ = false;
  x_ = Pose2();
  P_ = Eigen::Matrix3d::Identity();
  resetTrackingJumpGate();
}

void MapOdomEstimator::initialize(const Pose2 & z, const Eigen::Matrix3d & R)
{
  x_ = Pose2{z.x, z.y, wrapAngle(z.yaw)};
  P_ = 0.5 * (R + R.transpose());
  initialized_ = true;
  resetTrackingJumpGate();
}

void MapOdomEstimator::predict(double distance_travelled_m, double dyaw_rad, double dt_s)
{
  if (!initialized_) {
    return;
  }
  const double d = nonNegative(distance_travelled_m);
  const double a = nonNegative(std::abs(dyaw_rad));
  const double dt = nonNegative(dt_s);
  const double q_xy = params_.q_xy_per_m * d + params_.q_xy_per_s * dt;
  const double q_yaw =
    params_.q_yaw_per_rad * a + params_.q_yaw_per_m * d + params_.q_yaw_per_s * dt;
  P_(0, 0) += q_xy;
  P_(1, 1) += q_xy;
  P_(2, 2) += q_yaw;
}

Innovation MapOdomEstimator::evaluate(
  const Pose2 & z, const Eigen::Matrix3d & R, const Eigen::MatrixXd & basis) const
{
  Innovation out;
  if (!initialized_ || !validBasis(basis) || !R.allFinite() || !std::isfinite(z.x) ||
    !std::isfinite(z.y) || !std::isfinite(z.yaw))
  {
    return out;
  }
  const int k = static_cast<int>(basis.cols());
  const Eigen::Vector3d y = residualOf(z, x_);
  const Eigen::VectorXd y_o = basis.transpose() * y;
  const Eigen::MatrixXd S_o = basis.transpose() * (P_ + R) * basis;
  const Eigen::LDLT<Eigen::MatrixXd> ldlt(0.5 * (S_o + S_o.transpose()));
  if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) {
    return out;
  }
  const Eigen::VectorXd sol = ldlt.solve(y_o);
  const double nis = y_o.dot(sol);
  if (!std::isfinite(nis)) {
    return out;
  }

  const Eigen::Vector3d proj = basis * y_o;
  out.valid = true;
  out.residual = y;
  out.nis = nis;
  out.dof = k;
  out.chi2_threshold = chi2_threshold_[k - 1];
  out.passed_nis = nis <= out.chi2_threshold;
  out.correction_translation = std::hypot(proj.x(), proj.y());
  out.correction_yaw = std::abs(proj.z());
  out.passed_physical_limits = out.correction_translation <= params_.max_correction_translation_m &&
    out.correction_yaw <= params_.max_correction_yaw_rad;
  out.passed = out.passed_nis && out.passed_physical_limits;
  return out;
}

bool MapOdomEstimator::update(
  const Pose2 & z, const Eigen::Matrix3d & R, const Eigen::MatrixXd & basis)
{
  if (!initialized_ || !validBasis(basis) || !R.allFinite() || !std::isfinite(z.x) ||
    !std::isfinite(z.y) || !std::isfinite(z.yaw))
  {
    return false;
  }
  const int k = static_cast<int>(basis.cols());
  const Eigen::Vector3d y = residualOf(z, x_);
  const Eigen::VectorXd y_o = basis.transpose() * y;
  const Eigen::MatrixXd P_o = basis.transpose() * P_ * basis;
  const Eigen::MatrixXd R_o = basis.transpose() * R * basis;
  const Eigen::MatrixXd S_o = P_o + R_o;
  const Eigen::LDLT<Eigen::MatrixXd> ldlt(0.5 * (S_o + S_o.transpose()));
  if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) {
    return false;
  }
  // K_s = P_o S_o^-1 (k x k), full-space gain K = B K_s.
  const Eigen::MatrixXd K_s = ldlt.solve(P_o).transpose();
  const Eigen::MatrixXd K = basis * K_s;
  const Eigen::Vector3d dx = K * y_o;

  // Joseph form: P = (I - K H) P (I - K H)^T + K R_o K^T with H = B^T.
  const Eigen::Matrix3d A = Eigen::Matrix3d::Identity() - K * basis.transpose();
  Eigen::Matrix3d P_new = A * P_ * A.transpose() + K * R_o * K.transpose();
  P_new = 0.5 * (P_new + P_new.transpose());
  if (!dx.allFinite() || !P_new.allFinite() || k < 1) {
    return false;
  }

  x_.x += dx.x();
  x_.y += dx.y();
  x_.yaw = wrapAngle(x_.yaw + dx.z());
  P_ = P_new;
  return true;
}

void MapOdomEstimator::resetTrackingJumpGate()
{
  has_pending_tracking_jump_ = false;
  pending_tracking_jump_pose_ = Pose2();
  tracking_jump_confirmations_ = 0;
}

TrackingStepResult MapOdomEstimator::checkTrackingStep(
  const Pose2 & z, const Eigen::Matrix3d & R, const Eigen::MatrixXd & basis,
  const Innovation & innovation)
{
  TrackingStepResult out;
  if (!initialized_ || !innovation.valid || !innovation.passed || !validBasis(basis) ||
    !R.allFinite() || !std::isfinite(z.x) || !std::isfinite(z.y) || !std::isfinite(z.yaw))
  {
    resetTrackingJumpGate();
    return out;
  }

  const Eigen::Vector3d y = residualOf(z, x_);
  const Eigen::VectorXd y_o = basis.transpose() * y;
  const Eigen::MatrixXd P_o = basis.transpose() * P_ * basis;
  const Eigen::MatrixXd R_o = basis.transpose() * R * basis;
  const Eigen::MatrixXd S_o = P_o + R_o;
  const Eigen::LDLT<Eigen::MatrixXd> ldlt(0.5 * (S_o + S_o.transpose()));
  if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) {
    resetTrackingJumpGate();
    return out;
  }
  const Eigen::Vector3d dx = basis * (ldlt.solve(P_o).transpose() * y_o);
  if (!dx.allFinite()) {
    resetTrackingJumpGate();
    return out;
  }

  const double dx_trans = std::hypot(dx.x(), dx.y());
  const double dx_yaw = std::abs(dx.z());
  out.step_translation_m = std::max(innovation.correction_translation, dx_trans);
  out.step_yaw_rad = std::max(innovation.correction_yaw, dx_yaw);

  const bool exceeds_step =
    out.step_translation_m > params_.max_tracking_step_translation_m ||
    out.step_yaw_rad > params_.max_tracking_step_yaw_rad;
  if (!exceeds_step) {
    resetTrackingJumpGate();
    out.allowed = true;
    return out;
  }

  if (params_.tracking_jump_confirm_count <= 1) {
    resetTrackingJumpGate();
    out.allowed = true;
    out.confirmations = 1;
    return out;
  }

  const Eigen::Vector3d proj = basis * y_o;
  const Pose2 candidate{
    x_.x + proj.x(),
    x_.y + proj.y(),
    wrapAngle(x_.yaw + proj.z())
  };

  bool agrees_with_pending = false;
  if (has_pending_tracking_jump_) {
    const Eigen::Vector3d delta_proj =
      basis * (basis.transpose() * residualOf(candidate, pending_tracking_jump_pose_));
    const double delta_trans = std::hypot(delta_proj.x(), delta_proj.y());
    const double delta_yaw = std::abs(delta_proj.z());
    agrees_with_pending = delta_trans <= params_.max_tracking_step_translation_m &&
      delta_yaw <= params_.max_tracking_step_yaw_rad;
  }

  if (agrees_with_pending) {
    ++tracking_jump_confirmations_;
    pending_tracking_jump_pose_ = candidate;
    if (tracking_jump_confirmations_ >= params_.tracking_jump_confirm_count) {
      out.confirmations = tracking_jump_confirmations_;
      resetTrackingJumpGate();
      out.allowed = true;
      return out;
    }
    out.jump_pending = true;
    out.confirmations = tracking_jump_confirmations_;
    return out;
  }

  has_pending_tracking_jump_ = true;
  pending_tracking_jump_pose_ = candidate;
  tracking_jump_confirmations_ = 1;
  out.jump_pending = true;
  out.confirmations = 1;
  return out;
}

}  // namespace small_gicp_relocalization
