// Copyright 2024 Chen Jun
//
// ROS-free port of rm_vision_ws armor_tracker UKF.
// Source (verbatim math): /home/ben/VSG/reference/rm_vision_ws/src/rm_auto_aim/
//   armor_tracker/include/armor_tracker/unscented_kalman_filter.hpp
// Only the header guard was touched (rclcpp stripped); the filter math itself
// is byte-for-byte the original.

#ifndef ARMOR_TRACKER__UNSCENTED_KALMAN_FILTER_HPP_
#define ARMOR_TRACKER__UNSCENTED_KALMAN_FILTER_HPP_

#include <Eigen/Dense>
#include <functional>
#include <vector>

namespace rm_auto_aim
{

class UnscentedKalmanFilter
{
public:
  using VecVecFunc = std::function<Eigen::VectorXd(const Eigen::VectorXd &)>;
  using VecMatFunc = std::function<Eigen::MatrixXd(const Eigen::VectorXd &)>;
  using VoidMatFunc = std::function<Eigen::MatrixXd()>;

  UnscentedKalmanFilter(
    const VecVecFunc & f, const VecVecFunc & h, const VoidMatFunc & u_q, const VecMatFunc & u_r,
    const Eigen::MatrixXd & P0, double alpha = 1e-3, double beta = 2.0, double kappa = 0.0);

  Eigen::MatrixXd predict(const Eigen::VectorXd & u = Eigen::VectorXd::Zero(0));
  Eigen::MatrixXd update(const Eigen::VectorXd & z);
  void setState(const Eigen::VectorXd & x);
  Eigen::VectorXd getState() const;
  Eigen::MatrixXd getPPost() const { return P_post; }
  void resetPartialP(const std::vector<int> & indices, double value);
  Eigen::MatrixXd updateFromState(const Eigen::VectorXd & z);
  double getLastNIS() const;

private:
  void generateSigmaPoints(const Eigen::VectorXd & x, const Eigen::MatrixXd & P);
  Eigen::VectorXd weightedMeanWithAngleWrap(
    const std::vector<Eigen::VectorXd> & points, const Eigen::VectorXd & weights, int angle_index);
  Eigen::MatrixXd safeCholesky(const Eigen::MatrixXd & P);
  double normalizeAngle(double angle) const;

  int n_;
  int num_sigma_;
  double lambda_;

  Eigen::VectorXd Wm_;
  Eigen::VectorXd Wc_;

  std::vector<Eigen::VectorXd> sigma_points_;

  Eigen::VectorXd x_post;
  Eigen::VectorXd x_pri;
  Eigen::MatrixXd P_post;
  Eigen::MatrixXd P_pri;

  VecVecFunc f_;
  VecVecFunc h_;
  VoidMatFunc u_q_;
  VecMatFunc u_r_;

  double last_nis_{0.0};

  static constexpr int kYawIndex = 6;
};

}  // namespace rm_auto_aim

#endif  // ARMOR_TRACKER__UNSCENTED_KALMAN_FILTER_HPP_
