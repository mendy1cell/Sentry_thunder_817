// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.
// Modified 2026 Thunder Team

#ifndef SMALL_GICP_RELOCALIZATION__MAP_ODOM_ESTIMATOR_HPP_
#define SMALL_GICP_RELOCALIZATION__MAP_ODOM_ESTIMATOR_HPP_

#include <Eigen/Dense>

#include "small_gicp_relocalization/pose2.hpp"

namespace small_gicp_relocalization
{

// Chi-square survival function P(X > x) for dof in 1..3 (closed forms via
// erfc). Throws std::invalid_argument for another dof.
double chi2Survival(int dof, double x);

// Inverse of the survival function: the x with P(X > x) = tail_probability,
// found by bisection on chi2Survival(). dof in 1..3, probability in (0, 1);
// throws std::invalid_argument otherwise. Example (p = 0.001): 10.828,
// 13.816, 16.266 for dof 1, 2, 3.
double chi2InverseSurvival(int dof, double tail_probability);

struct MapOdomEstimatorParams
{
  // Process noise. map->odom is quasi-static; the covariance grows only to
  // model LIO drift, so predict() never moves the state.
  // Added to the x and y variance: q_xy_per_m * distance + q_xy_per_s * dt.
  double q_xy_per_m = 1e-4;   // [m^2 / m]   (1 cm std after 1 m of travel)
  double q_xy_per_s = 1e-6;   // [m^2 / s]
  // Added to the yaw variance:
  // q_yaw_per_rad * |dyaw| + q_yaw_per_m * distance + q_yaw_per_s * dt.
  double q_yaw_per_rad = 1e-4;  // [rad^2 / rad]
  double q_yaw_per_m = 1e-6;    // [rad^2 / m]
  double q_yaw_per_s = 1e-8;    // [rad^2 / s]

  // Upper-tail probability of the NIS gate (false rejection rate).
  double nis_tail_probability = 1e-3;

  // Physical limits on the projected correction (what the measurement asks
  // the estimate to move by, before the Kalman gain).
  double max_correction_translation_m = 1.5;
  double max_correction_yaw_rad = 0.2617993877991494;  // 15 deg

  // Strict per-update slew-rate / single-step jump gate during TRACKING mode.
  // Any update exceeding these limits requires consecutive agreeing scans
  // before being applied.
  double max_tracking_step_translation_m = 0.25;
  double max_tracking_step_yaw_rad = 0.20;
  int tracking_jump_confirm_count = 2;
};

struct TrackingStepResult
{
  bool allowed = false;
  bool jump_pending = false;
  int confirmations = 0;
  double step_translation_m = 0.0;
  double step_yaw_rad = 0.0;
};

struct Innovation
{
  // false when the input was unusable (no observable direction, non-finite
  // values, non-orthonormal basis, singular S). Then passed == false and the
  // other fields are not meaningful; a caller must treat dof == 0 as a weak
  // observation, not as a conflict with the estimate.
  bool valid = false;

  Eigen::Vector3d residual = Eigen::Vector3d::Zero();  // z - x, yaw wrapped
  double nis = 0.0;             // y_o^T S_o^-1 y_o in the observable subspace
  int dof = 0;                  // rank of the observable basis
  double chi2_threshold = 0.0;  // chi2 inverse survival at the tail probability
  bool passed_nis = false;

  // Magnitude of the projected correction B B^T y.
  double correction_translation = 0.0;  // [m]
  double correction_yaw = 0.0;          // [rad]
  bool passed_physical_limits = false;

  bool passed = false;  // valid && passed_nis && passed_physical_limits
};

// Three-state Kalman filter on map->odom (x, y, yaw in the map frame).
//
// Observations are restricted to an observable subspace given as an
// orthonormal basis B (3 x k). The update works in subspace coordinates
// s = B^T x with prior covariance P_o = B^T P B, so the state only moves
// inside span(B) and the unobservable components stay exactly unchanged
// (a textbook update would leak through cross-covariance). This is the
// optimal gain among gains of the form B K_s; for B = I it is the standard
// Kalman filter. The covariance uses the Joseph form with that gain.
class MapOdomEstimator
{
public:
  // Throws std::invalid_argument for an invalid nis_tail_probability.
  explicit MapOdomEstimator(const MapOdomEstimatorParams & params = MapOdomEstimatorParams());

  const MapOdomEstimatorParams & params() const {return params_;}

  void reset();
  // x = z, P = R.
  void initialize(const Pose2 & z, const Eigen::Matrix3d & R);
  bool initialized() const {return initialized_;}
  const Pose2 & pose() const {return x_;}
  const Eigen::Matrix3d & covariance() const {return P_;}

  // Covariance growth by the travelled distance, absolute yaw change and time
  // of the LIO since the last call. Negative or non-finite inputs count as 0.
  // No-op before initialize().
  void predict(double distance_travelled_m, double dyaw_rad, double dt_s);

  // Gate for a measurement (z, R) seen through `basis` (3 x k, orthonormal).
  Innovation evaluate(
    const Pose2 & z, const Eigen::Matrix3d & R, const Eigen::MatrixXd & basis) const;

  // Kalman update in the observable subspace. Returns false and leaves the
  // state untouched when not initialized or the inputs are unusable. It does
  // not apply the gate; call evaluate() first.
  bool update(const Pose2 & z, const Eigen::Matrix3d & R, const Eigen::MatrixXd & basis);

  // Resets consecutive tracking-jump confirmation state.
  void resetTrackingJumpGate();

  // Slew-rate / single-step jump gate for TRACKING mode. Rejects a single
  // large jump until `tracking_jump_confirm_count` consecutive scans agree.
  TrackingStepResult checkTrackingStep(
    const Pose2 & z, const Eigen::Matrix3d & R, const Eigen::MatrixXd & basis,
    const Innovation & innovation);

  int pendingTrackingJumpConfirmations() const {return tracking_jump_confirmations_;}

private:
  MapOdomEstimatorParams params_;
  double chi2_threshold_[3];  // dof 1..3
  bool initialized_ = false;
  Pose2 x_;
  Eigen::Matrix3d P_ = Eigen::Matrix3d::Identity();
  bool has_pending_tracking_jump_ = false;
  Pose2 pending_tracking_jump_pose_;
  int tracking_jump_confirmations_ = 0;
};

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__MAP_ODOM_ESTIMATOR_HPP_
