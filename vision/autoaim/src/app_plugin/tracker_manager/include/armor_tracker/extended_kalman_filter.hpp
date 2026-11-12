// Copyright 2022 Chen Jun
//
// ROS-free port of rm_vision_ws armor_tracker EKF.
// Source (verbatim math): /home/ben/VSG/reference/rm_vision_ws/src/rm_auto_aim/
//   armor_tracker/include/armor_tracker/extended_kalman_filter.hpp
// Only the header guard / include layout were touched (rclcpp stripped);
// the filter math itself is byte-for-byte the original.

#ifndef ARMOR_PROCESSOR__KALMAN_FILTER_HPP_
#define ARMOR_PROCESSOR__KALMAN_FILTER_HPP_

#include <Eigen/Dense>
#include <functional>
#include <vector>

namespace rm_auto_aim
{

class ExtendedKalmanFilter
{
public:
  ExtendedKalmanFilter() = default;

  using VecVecFunc = std::function<Eigen::VectorXd(const Eigen::VectorXd &)>;
  using VecMatFunc = std::function<Eigen::MatrixXd(const Eigen::VectorXd &)>;
  using VoidMatFunc = std::function<Eigen::MatrixXd()>;

  explicit ExtendedKalmanFilter(
    const VecVecFunc & f, const VecVecFunc & h, const VecMatFunc & j_f, const VecMatFunc & j_h,
    const VoidMatFunc & u_q, const VecMatFunc & u_r, const Eigen::MatrixXd & P0);

  // Set the initial state
  void setState(const Eigen::VectorXd & x0);

  // Reset P_post diagonal elements for specific indices to reduce
  // excessive Kalman gain after state discontinuities (e.g. armor jump)
  void resetPartialP(const std::vector<int> & indices, double value);

  // Perform measurement update using current x_post/P_post as prior.
  // Used after setState() + resetPartialP() to correct the state in-place
  // (e.g. after armor jump), without requiring a separate predict() call.
  Eigen::MatrixXd updateFromState(const Eigen::VectorXd & z);

  // Accessors for posterior state and covariance (used by tests)
  Eigen::MatrixXd getPPost() const { return P_post; }
  Eigen::VectorXd getState() const { return x_post; }
  double getLastNIS() const { return last_nis_; }

  // Compute a predicted state
  Eigen::MatrixXd predict();

  // Update the estimated state based on measurement
  Eigen::MatrixXd update(const Eigen::VectorXd & z);

private:
  // Process nonlinear vector function
  VecVecFunc f;
  // Observation nonlinear vector function
  VecVecFunc h;
  // Jacobian of f()
  VecMatFunc jacobian_f;
  Eigen::MatrixXd F;
  // Jacobian of h()
  VecMatFunc jacobian_h;
  Eigen::MatrixXd H;
  // Process noise covariance matrix
  VoidMatFunc update_Q;
  Eigen::MatrixXd Q;
  // Measurement noise covariance matrix
  VecMatFunc update_R;
  Eigen::MatrixXd R;

  // Priori error estimate covariance matrix
  Eigen::MatrixXd P_pri;
  // Posteriori error estimate covariance matrix
  Eigen::MatrixXd P_post;

  // Kalman gain
  Eigen::MatrixXd K;

  // System dimensions
  int n;

  // N-size identity
  Eigen::MatrixXd I;

  // Priori state
  Eigen::VectorXd x_pri;
  // Posteriori state
  Eigen::VectorXd x_post;

  double last_nis_{0.0};
};

}  // namespace rm_auto_aim

#endif  // ARMOR_PROCESSOR__KALMAN_FILTER_HPP_
