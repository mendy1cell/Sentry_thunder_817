// Extended Kalman Filter with auto differentiation using Ceres Jet
// Adapted from FYT2024_vision rm_utils

#ifndef RUNE_SOLVER_EXTENDED_KALMAN_FILTER_HPP_
#define RUNE_SOLVER_EXTENDED_KALMAN_FILTER_HPP_

#include <Eigen/Dense>
#include <ceres/jet.h>
#include <functional>

namespace rm_rune {

template <int N_X, int N_Z, class PredicFunc, class MeasureFunc>
class ExtendedKalmanFilter {
public:
  ExtendedKalmanFilter() = default;

  using MatrixXX = Eigen::Matrix<double, N_X, N_X>;
  using MatrixZX = Eigen::Matrix<double, N_Z, N_X>;
  using MatrixXZ = Eigen::Matrix<double, N_X, N_Z>;
  using MatrixZZ = Eigen::Matrix<double, N_Z, N_Z>;
  using MatrixX1 = Eigen::Matrix<double, N_X, 1>;
  using MatrixZ1 = Eigen::Matrix<double, N_Z, 1>;

  using UpdateQFunc = std::function<MatrixXX()>;
  using UpdateRFunc = std::function<MatrixZZ(const MatrixZ1 &z)>;

  explicit ExtendedKalmanFilter(const PredicFunc &f, const MeasureFunc &h,
                                const UpdateQFunc &u_q, const UpdateRFunc &u_r,
                                const MatrixXX &P0) noexcept
      : f(f), h(h), update_Q(u_q), update_R(u_r), P_post(P0) {
    F = MatrixXX::Zero();
    H = MatrixZX::Zero();
  }

  void setState(const MatrixX1 &x0) noexcept { x_post = x0; }

  MatrixX1 predict() noexcept {
    ceres::Jet<double, N_X> x_e_jet[N_X];
    for (int i = 0; i < N_X; ++i) {
      x_e_jet[i].a = x_post[i];
      x_e_jet[i].v[i] = 1.;
    }
    ceres::Jet<double, N_X> x_p_jet[N_X];
    f(x_e_jet, x_p_jet);

    for (int i = 0; i < N_X; ++i) {
      x_pri[i] = x_p_jet[i].a;
      F.block(i, 0, 1, N_X) = x_p_jet[i].v.transpose();
    }

    Q = update_Q();
    P_pri = F * P_post * F.transpose() + Q;
    x_post = x_pri;

    return x_pri;
  }

  MatrixX1 update(const MatrixZ1 &z) noexcept {
    ceres::Jet<double, N_X> x_p_jet[N_X];
    for (int i = 0; i < N_X; i++) {
      x_p_jet[i].a = x_pri[i];
      x_p_jet[i].v[i] = 1;
    }
    ceres::Jet<double, N_X> z_p_jet[N_Z];
    h(x_p_jet, z_p_jet);

    MatrixZ1 z_pri;
    for (int i = 0; i < N_Z; i++) {
      z_pri[i] = z_p_jet[i].a;
      H.block(i, 0, 1, N_X) = z_p_jet[i].v.transpose();
    }

    R = update_R(z);
    K = P_pri * H.transpose() * (H * P_pri * H.transpose() + R).inverse();
    x_post = x_post + K * (z - z_pri);
    P_post = (MatrixXX::Identity() - K * H) * P_pri;
    return x_post;
  }

private:
  PredicFunc f;
  MatrixXX F;
  MeasureFunc h;
  MatrixZX H;
  UpdateQFunc update_Q;
  MatrixXX Q;
  UpdateRFunc update_R;
  MatrixZZ R;

  MatrixXX P_pri;
  MatrixXX P_post;

  MatrixXZ K;

  MatrixX1 x_pri;
  MatrixX1 x_post;
};

} // namespace rm_rune

#endif // RUNE_SOLVER_EXTENDED_KALMAN_FILTER_HPP_
