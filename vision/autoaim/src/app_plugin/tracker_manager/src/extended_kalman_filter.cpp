// Copyright 2022 Chen Jun
//
// ROS-free port of rm_vision_ws armor_tracker EKF.
// Source (verbatim math): /home/ben/VSG/reference/rm_vision_ws/src/rm_auto_aim/
//   armor_tracker/src/extended_kalman_filter.cpp

#include "armor_tracker/extended_kalman_filter.hpp"

namespace rm_auto_aim
{
ExtendedKalmanFilter::ExtendedKalmanFilter(
  const VecVecFunc & f, const VecVecFunc & h, const VecMatFunc & j_f, const VecMatFunc & j_h,
  const VoidMatFunc & u_q, const VecMatFunc & u_r, const Eigen::MatrixXd & P0)
: f(f),
  h(h),
  jacobian_f(j_f),
  jacobian_h(j_h),
  update_Q(u_q),
  update_R(u_r),
  P_post(P0),
  n(P0.rows()),
  I(Eigen::MatrixXd::Identity(n, n)),
  x_pri(n),
  x_post(n)
{
}

void ExtendedKalmanFilter::setState(const Eigen::VectorXd & x0) { x_post = x0; }

void ExtendedKalmanFilter::resetPartialP(const std::vector<int> & indices, double value)
{
  for (const auto & idx : indices) {
    // Reset the diagonal element
    P_post(idx, idx) = value;
    // Zero out the cross-correlation terms
    for (int i = 0; i < n; ++i) {
      if (i != idx) {
        P_post(idx, i) = 0;
        P_post(i, idx) = 0;
      }
    }
  }
}

Eigen::MatrixXd ExtendedKalmanFilter::updateFromState(const Eigen::VectorXd & z)
{
  // Use current x_post / P_post as prior (no predict step)
  x_pri = x_post;
  P_pri = P_post;

  H = jacobian_h(x_pri), R = update_R(z);

  K = P_pri * H.transpose() * (H * P_pri * H.transpose() + R).inverse();
  x_post = x_pri + K * (z - h(x_pri));
  P_post = (I - K * H) * P_pri;

  return x_post;
}

Eigen::MatrixXd ExtendedKalmanFilter::predict()
{
  F = jacobian_f(x_post), Q = update_Q();

  x_pri = f(x_post);
  P_pri = F * P_post * F.transpose() + Q;

  // handle the case when there will be no measurement before the next predict
  x_post = x_pri;
  P_post = P_pri;

  return x_pri;
}

Eigen::MatrixXd ExtendedKalmanFilter::update(const Eigen::VectorXd & z)
{
  H = jacobian_h(x_pri), R = update_R(z);

  Eigen::VectorXd innovation = z - h(x_pri);
  Eigen::MatrixXd S = H * P_pri * H.transpose() + R;
  Eigen::MatrixXd S_inv = S.inverse();
  K = P_pri * H.transpose() * S_inv;
  x_post = x_pri + K * innovation;
  last_nis_ = innovation.transpose() * S_inv * innovation;
  P_post = (I - K * H) * P_pri;

  return x_post;
}

}  // namespace rm_auto_aim
