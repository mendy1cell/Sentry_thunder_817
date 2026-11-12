// T6 ported gtest: rm_vision_ws armor_tracker test_ekf.cpp (ROS stripped).
// Source: /home/ben/VSG/reference/rm_vision_ws/src/rm_auto_aim/armor_tracker/test/test_ekf.cpp
// The test body is the original — only the include path changed
// (armor_tracker/extended_kalman_filter.hpp now lives in tracker_manager).

#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <cmath>

#include "armor_tracker/extended_kalman_filter.hpp"

using namespace rm_auto_aim;

// Helper: create a test EKF with 12D CV model
// State: [xc, vxc, yc, vyc, za, vza, yaw, vyaw, r, xa, ya, dz2]
ExtendedKalmanFilter createTestEKF(double dt, const Eigen::VectorXd & x0, bool zero_q = false)
{
  // f: CV model with given dt
  auto f = [dt](const Eigen::VectorXd & x) -> Eigen::VectorXd {
    Eigen::VectorXd x_next(12);
    x_next(0) = x(0) + x(1) * dt;
    x_next(1) = x(1);
    x_next(2) = x(2) + x(3) * dt;
    x_next(3) = x(3);
    x_next(4) = x(4) + x(5) * dt;
    x_next(5) = x(5);
    x_next(6) = x(6) + x(7) * dt;
    x_next(7) = x(7);
    x_next(8) = x(8);
    x_next(9) = x(9);
    x_next(10) = x(10);
    x_next(11) = x(11);
    return x_next;
  };

  // h: xa = xc - r*cos(yaw), ya = yc - r*sin(yaw), za = za, z_yaw = yaw
  auto h = [](const Eigen::VectorXd & x) -> Eigen::VectorXd {
    Eigen::VectorXd z(4);
    z(0) = x(0) - x(8) * std::cos(x(6));
    z(1) = x(2) - x(8) * std::sin(x(6));
    z(2) = x(4);
    z(3) = x(6);
    return z;
  };

  auto j_f = [dt](const Eigen::VectorXd & /*x*/) -> Eigen::MatrixXd {
    Eigen::MatrixXd F = Eigen::MatrixXd::Identity(12, 12);
    F(0, 1) = dt;
    F(2, 3) = dt;
    F(4, 5) = dt;
    F(6, 7) = dt;
    return F;
  };

  auto j_h = [](const Eigen::VectorXd & x) -> Eigen::MatrixXd {
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(4, 12);
    double yaw = x(6);
    double r = x(8);
    H(0, 0) = 1.0;
    H(0, 6) = r * std::sin(yaw);
    H(0, 8) = -std::cos(yaw);
    H(1, 2) = 1.0;
    H(1, 6) = -r * std::cos(yaw);
    H(1, 8) = -std::sin(yaw);
    H(2, 4) = 1.0;
    H(3, 6) = 1.0;
    return H;
  };

  auto u_q = [zero_q]() -> Eigen::MatrixXd {
    if (zero_q) {
      return Eigen::MatrixXd::Zero(12, 12);
    }
    Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(12, 12);
    double s2_xyz = 20.0;
    double s2_yaw = 100.0;
    double s2_r = 800.0;
    Q(0, 0) = s2_xyz;
    Q(1, 1) = s2_xyz;
    Q(2, 2) = s2_xyz;
    Q(3, 3) = s2_xyz;
    Q(4, 4) = s2_xyz;
    Q(5, 5) = s2_xyz;
    Q(6, 6) = s2_yaw;
    Q(7, 7) = s2_yaw;
    Q(8, 8) = s2_r;
    Q(9, 9) = s2_xyz;
    Q(10, 10) = s2_xyz;
    Q(11, 11) = 0.0;
    return Q;
  };

  auto u_r = [](const Eigen::VectorXd & /*z*/) -> Eigen::MatrixXd {
    Eigen::MatrixXd R = Eigen::MatrixXd::Zero(4, 4);
    R(0, 0) = 0.01;
    R(1, 1) = 0.01;
    R(2, 2) = 0.01;
    R(3, 3) = 0.001;
    return R;
  };

  Eigen::MatrixXd P0 = Eigen::MatrixXd::Zero(12, 12);
  P0.diagonal() << 0.1, 10.0, 0.1, 10.0, 0.1, 10.0, 0.1, 10.0, 0.1, 0.1, 0.01, 0.01;

  ExtendedKalmanFilter ekf(f, h, j_f, j_h, u_q, u_r, P0);
  ekf.setState(x0);
  return ekf;
}

TEST(ExtendedKalmanFilter, EKF_Predict_ZeroVelocity)
{
  Eigen::VectorXd x0(12);
  x0 << 1.0, 0.0, 2.0, 0.0, 0.3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;

  double dt = 0.033;
  auto ekf = createTestEKF(dt, x0);
  ekf.predict();

  // With zero velocity, position should remain unchanged
  EXPECT_NEAR(ekf.getState()(0), 1.0, 1e-10);
  EXPECT_NEAR(ekf.getState()(2), 2.0, 1e-10);
  EXPECT_NEAR(ekf.getState()(4), 0.3, 1e-10);
}

TEST(ExtendedKalmanFilter, EKF_Predict_ConstantVelocity)
{
  Eigen::VectorXd x0(12);
  x0 << 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;

  double dt = 0.1;
  auto ekf = createTestEKF(dt, x0);
  ekf.predict();

  EXPECT_NEAR(ekf.getState()(0), 0.1, 1e-10);
}

TEST(ExtendedKalmanFilter, EKF_Update_PerfectMeasurement)
{
  Eigen::VectorXd x0(12);
  x0 << 1.0, 0.0, 2.0, 0.0, 0.3, 0.0, 0.0, 0.0, 0.2, 0.2, 0.0, 0.0;

  Eigen::VectorXd z(4);
  z << 0.8, 2.0, 0.3, 0.0;

  double dt = 0.033;
  auto ekf = createTestEKF(dt, x0);
  ekf.predict();
  ekf.update(z);

  for (int i = 0; i < 12; ++i) {
    EXPECT_NEAR(ekf.getState()(i), x0(i), 1e-4);
  }
}

TEST(ExtendedKalmanFilter, EKF_Update_Innovation)
{
  Eigen::VectorXd x0(12);
  x0 << 1.0, 0.0, 2.0, 0.0, 0.3, 0.0, 0.0, 0.0, 0.2, 0.2, 0.0, 0.0;

  Eigen::VectorXd z(4);
  z << 0.9, 2.0, 0.3, 0.0;

  double dt = 0.033;
  auto ekf = createTestEKF(dt, x0);
  ekf.predict();
  ekf.update(z);

  EXPECT_GT(ekf.getState()(0), x0(0));
}

TEST(ExtendedKalmanFilter, EKF_ResetPartialP)
{
  Eigen::VectorXd x0 = Eigen::VectorXd::Zero(12);
  double dt = 0.033;
  auto ekf = createTestEKF(dt, x0);

  ekf.resetPartialP({6}, 1.0);

  auto P = ekf.getPPost();
  EXPECT_NEAR(P(6, 6), 1.0, 1e-10);
  EXPECT_NEAR(P(6, 0), 0.0, 1e-10);
}

TEST(ExtendedKalmanFilter, EKF_UpdateFromState)
{
  Eigen::VectorXd x0(12);
  x0 << 1.0, 0.0, 2.0, 0.0, 0.3, 0.0, 0.1, 0.0, 0.2, 0.2, 0.0, 0.0;

  Eigen::VectorXd z(4);
  z << 0.85, 1.95, 0.31, 0.12;

  double dt = 0.0;
  auto ekf_a = createTestEKF(dt, x0, true);
  ekf_a.predict();
  ekf_a.update(z);

  auto ekf_b = createTestEKF(dt, x0, true);
  ekf_b.updateFromState(z);

  for (int i = 0; i < 12; ++i) {
    EXPECT_NEAR(ekf_a.getState()(i), ekf_b.getState()(i), 1e-4);
  }
}

TEST(ExtendedKalmanFilter, NIS_NormalMeasurement)
{
  Eigen::VectorXd x0(12);
  x0 << 1.0, 0.0, 2.0, 0.0, 0.3, 0.0, 0.0, 0.0, 0.2, 0.2, 0.0, 0.0;

  Eigen::VectorXd z(4);
  z << 0.8, 2.0, 0.3, 0.0;

  double dt = 0.033;
  auto ekf = createTestEKF(dt, x0);
  ekf.predict();
  ekf.update(z);

  EXPECT_LT(ekf.getLastNIS(), 1.0);
}

TEST(ExtendedKalmanFilter, NIS_DivergentMeasurement)
{
  Eigen::VectorXd x0(12);
  x0 << 1.0, 0.0, 2.0, 0.0, 0.3, 0.0, 0.0, 0.0, 0.2, 0.2, 0.0, 0.0;

  Eigen::VectorXd z(4);
  z << 0.8 + 10.0, 2.0 + 10.0, 0.3 + 10.0, 0.0 + 10.0;

  double dt = 0.033;
  auto ekf = createTestEKF(dt, x0);
  ekf.predict();
  ekf.update(z);

  EXPECT_GT(ekf.getLastNIS(), 9.49);
}
