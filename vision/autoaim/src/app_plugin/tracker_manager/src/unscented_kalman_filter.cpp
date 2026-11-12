// Copyright 2024 Chen Jun
//
// ROS-free port of rm_vision_ws armor_tracker UKF.
// Source (verbatim math): /home/ben/VSG/reference/rm_vision_ws/src/rm_auto_aim/
//   armor_tracker/src/unscented_kalman_filter.cpp

#include "armor_tracker/unscented_kalman_filter.hpp"

#include "common/math.hpp"

#include <algorithm>
#include <cmath>

namespace rm_auto_aim
{

UnscentedKalmanFilter::UnscentedKalmanFilter(
  const VecVecFunc & f, const VecVecFunc & h, const VoidMatFunc & u_q, const VecMatFunc & u_r,
  const Eigen::MatrixXd & P0, double alpha, double beta, double kappa)
: n_(P0.rows()),
  num_sigma_(2 * n_ + 1),
  lambda_(alpha * alpha * (n_ + kappa) - n_),
  Wm_(Eigen::VectorXd::Zero(num_sigma_)),
  Wc_(Eigen::VectorXd::Zero(num_sigma_)),
  x_post(Eigen::VectorXd::Zero(n_)),
  x_pri(Eigen::VectorXd::Zero(n_)),
  P_post(P0),
  P_pri(P0),
  f_(f),
  h_(h),
  u_q_(u_q),
  u_r_(u_r)
{
  const double scale = n_ + lambda_;
  Wm_(0) = lambda_ / scale;
  Wc_(0) = Wm_(0) + (1.0 - alpha * alpha + beta);

  for (int i = 1; i < num_sigma_; ++i) {
    Wm_(i) = 1.0 / (2.0 * scale);
    Wc_(i) = Wm_(i);
  }
}

void UnscentedKalmanFilter::setState(const Eigen::VectorXd & x) { x_post = x; }

Eigen::VectorXd UnscentedKalmanFilter::getState() const { return x_post; }

double UnscentedKalmanFilter::getLastNIS() const { return last_nis_; }

void UnscentedKalmanFilter::resetPartialP(const std::vector<int> & indices, double value)
{
  for (const auto & idx : indices) {
    P_post(idx, idx) = value;
    for (int i = 0; i < n_; ++i) {
      if (i != idx) {
        P_post(idx, i) = 0.0;
        P_post(i, idx) = 0.0;
      }
    }
  }
}

Eigen::MatrixXd UnscentedKalmanFilter::predict(const Eigen::VectorXd & /*u*/)
{
  generateSigmaPoints(x_post, P_post);

  std::vector<Eigen::VectorXd> propagated(num_sigma_);
  for (int i = 0; i < num_sigma_; ++i) {
    propagated[i] = f_(sigma_points_[i]);
  }

  x_pri = weightedMeanWithAngleWrap(propagated, Wm_, kYawIndex);

  P_pri = u_q_();
  for (int i = 0; i < num_sigma_; ++i) {
    Eigen::VectorXd diff = propagated[i] - x_pri;
    diff(kYawIndex) = normalizeAngle(diff(kYawIndex));
    P_pri += Wc_(i) * diff * diff.transpose();
  }
  P_pri = (P_pri + P_pri.transpose()) / 2.0;

  x_post = x_pri;
  P_post = P_pri;

  return x_pri;
}

Eigen::MatrixXd UnscentedKalmanFilter::update(const Eigen::VectorXd & z)
{
  generateSigmaPoints(x_pri, P_pri);

  std::vector<Eigen::VectorXd> z_pred(num_sigma_);
  for (int i = 0; i < num_sigma_; ++i) {
    z_pred[i] = h_(sigma_points_[i]);
  }

  Eigen::VectorXd z_hat = Eigen::VectorXd::Zero(z.size());
  for (int i = 0; i < num_sigma_; ++i) {
    z_hat += Wm_(i) * z_pred[i];
  }

  Eigen::MatrixXd S = u_r_(z);
  Eigen::MatrixXd Pxz = Eigen::MatrixXd::Zero(n_, z.size());
  for (int i = 0; i < num_sigma_; ++i) {
    Eigen::VectorXd dz = z_pred[i] - z_hat;
    Eigen::VectorXd dx = sigma_points_[i] - x_pri;
    dx(kYawIndex) = normalizeAngle(dx(kYawIndex));

    S += Wc_(i) * dz * dz.transpose();
    Pxz += Wc_(i) * dx * dz.transpose();
  }
  S = (S + S.transpose()) / 2.0;

  Eigen::MatrixXd S_inv = S.inverse();
  Eigen::MatrixXd K = Pxz * S_inv;
  Eigen::VectorXd innovation = z - z_hat;

  x_post = x_pri + K * innovation;
  x_post(kYawIndex) = normalizeAngle(x_post(kYawIndex));
  P_post = P_pri - K * S * K.transpose();
  P_post = (P_post + P_post.transpose()) / 2.0;
  last_nis_ = innovation.transpose() * S_inv * innovation;

  return x_post;
}

Eigen::MatrixXd UnscentedKalmanFilter::updateFromState(const Eigen::VectorXd & z)
{
  x_pri = x_post;
  P_pri = P_post;
  return update(z);
}
//根据均值方差生成sigma点，进行非线性变换后再根据权重计算新的均值方差，角度特殊处理避免跳变，数值稳定性处理保证正定矩阵分解成功
void UnscentedKalmanFilter::generateSigmaPoints(
  const Eigen::VectorXd & x, const Eigen::MatrixXd & P)
{
  sigma_points_.assign(num_sigma_, Eigen::VectorXd::Zero(n_));
  sigma_points_[0] = x;

  Eigen::MatrixXd L = safeCholesky((n_ + lambda_) * P);
  for (int i = 0; i < n_; ++i) {
    sigma_points_[i + 1] = x + L.col(i);
    sigma_points_[n_ + i + 1] = x - L.col(i);
  }
}
//很巧妙的将角度映射到单位圆上平均，避免角度平均角度跳变
Eigen::VectorXd UnscentedKalmanFilter::weightedMeanWithAngleWrap(
  const std::vector<Eigen::VectorXd> & points, const Eigen::VectorXd & weights, int angle_index)
{
  Eigen::VectorXd mean = Eigen::VectorXd::Zero(points[0].size());

  for (int d = 0; d < mean.size(); ++d) {
    if (d == angle_index) {
      double sin_sum = 0.0;
      double cos_sum = 0.0;
      for (int i = 0; i < num_sigma_; ++i) {
        sin_sum += weights(i) * std::sin(points[i](d));
        cos_sum += weights(i) * std::cos(points[i](d));
      }
      mean(d) = std::atan2(sin_sum, cos_sum);
    } else {
      for (int i = 0; i < num_sigma_; ++i) {
        mean(d) += weights(i) * points[i](d);
      }
    }
  }

  return mean;
}
//多重保护的正定矩阵分解，得到特征根，表征各个维度的方差，保证数值稳定性
Eigen::MatrixXd UnscentedKalmanFilter::safeCholesky(const Eigen::MatrixXd & P)
{
  Eigen::MatrixXd Psym = (P + P.transpose()) / 2.0;

  for (int i = 0; i < Psym.rows(); ++i) {
    Psym(i, i) = std::max(Psym(i, i), 1e-8);
  }

  Eigen::LLT<Eigen::MatrixXd> llt(Psym);
  if (llt.info() == Eigen::Success) {
    return llt.matrixL();
  }

  Psym += 1e-6 * Eigen::MatrixXd::Identity(Psym.rows(), Psym.cols());
  llt.compute(Psym);
  if (llt.info() == Eigen::Success) {
    return llt.matrixL();
  }

  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(Psym);
  Eigen::VectorXd eigenvalues = solver.eigenvalues().cwiseMax(1e-8);
  Eigen::MatrixXd repaired =
    solver.eigenvectors() * eigenvalues.asDiagonal() * solver.eigenvectors().transpose();
  llt.compute((repaired + repaired.transpose()) / 2.0);

  return llt.matrixL();
}

double UnscentedKalmanFilter::normalizeAngle(double angle) const
{
  return common::normalizeAnglePi(angle);
}

}  // namespace rm_auto_aim
