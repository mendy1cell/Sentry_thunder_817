// T6 ported gtest: rm_vision_ws armor_tracker test_ukf.cpp (ROS stripped).
// Source: /home/ben/VSG/reference/rm_vision_ws/src/rm_auto_aim/armor_tracker/test/test_ukf.cpp
// The test body is the original — only the include paths changed.

#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <cmath>

#include "armor_tracker/extended_kalman_filter.hpp"
#include "armor_tracker/unscented_kalman_filter.hpp"
#include "common/math.hpp"

using namespace rm_auto_aim;

namespace
{

auto createProcessModel(double dt)
{
  return [dt](const Eigen::VectorXd & x) -> Eigen::VectorXd {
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
}

auto createObservationModel()
{
  return [](const Eigen::VectorXd & x) -> Eigen::VectorXd {
    Eigen::VectorXd z(4);
    z(0) = x(0) - x(8) * std::cos(x(6));
    z(1) = x(2) - x(8) * std::sin(x(6));
    z(2) = x(4);
    z(3) = x(6);
    return z;
  };
}

auto createProcessNoise(bool zero_q)
{
  return [zero_q]() -> Eigen::MatrixXd {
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
}

auto createMeasurementNoise()
{
  return [](const Eigen::VectorXd & /*z*/) -> Eigen::MatrixXd {
    Eigen::MatrixXd R = Eigen::MatrixXd::Zero(4, 4);
    R(0, 0) = 0.01;
    R(1, 1) = 0.01;
    R(2, 2) = 0.01;
    R(3, 3) = 0.001;
    return R;
  };
}

Eigen::MatrixXd createInitialCovariance()
{
  Eigen::MatrixXd P0 = Eigen::MatrixXd::Zero(12, 12);
  P0.diagonal() << 0.1, 10.0, 0.1, 10.0, 0.1, 10.0, 0.1, 10.0, 0.1, 0.1, 0.01, 0.01;
  return P0;
}

UnscentedKalmanFilter createTestUKF(
  double dt, const Eigen::VectorXd & x0, bool zero_q = false,
  const Eigen::MatrixXd & P0 = createInitialCovariance())
{
  UnscentedKalmanFilter ukf(
    createProcessModel(dt), createObservationModel(), createProcessNoise(zero_q),
    createMeasurementNoise(), P0);
  ukf.setState(x0);
  return ukf;
}

ExtendedKalmanFilter createComparableEKF(double dt, const Eigen::VectorXd & x0, bool zero_q = false)
{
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

  ExtendedKalmanFilter ekf(
    createProcessModel(dt), createObservationModel(), j_f, j_h, createProcessNoise(zero_q),
    createMeasurementNoise(), createInitialCovariance());
  ekf.setState(x0);
  return ekf;
}

}  // namespace

TEST(UnscentedKalmanFilter, UKF_Predict_ZeroVelocity)
{
  Eigen::VectorXd x0(12);
  x0 << 1.0, 0.0, 2.0, 0.0, 0.3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;

  auto ukf = createTestUKF(0.033, x0);
  ukf.predict();

  EXPECT_NEAR(ukf.getState()(0), 1.0, 1e-9);
  EXPECT_NEAR(ukf.getState()(2), 2.0, 1e-9);
  EXPECT_NEAR(ukf.getState()(4), 0.3, 1e-9);
}

TEST(UnscentedKalmanFilter, UKF_Predict_ConstantVelocity)
{
  Eigen::VectorXd x0(12);
  x0 << 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;

  auto ukf = createTestUKF(0.1, x0);
  ukf.predict();

  EXPECT_NEAR(ukf.getState()(0), 0.1, 1e-4);
}

TEST(UnscentedKalmanFilter, UKF_Update_PerfectMeasurement)
{
  Eigen::VectorXd x0(12);
  x0 << 1.0, 0.0, 2.0, 0.0, 0.3, 0.0, 0.0, 0.0, 0.2, 0.2, 0.0, 0.0;

  Eigen::VectorXd z(4);
  z << 0.8, 2.0, 0.3, 0.0;

  Eigen::MatrixXd P0 = Eigen::MatrixXd::Identity(12, 12) * 1e-6;
  auto ukf = createTestUKF(0.033, x0, true, P0);
  ukf.predict();
  ukf.update(z);

  for (int i = 0; i < 12; ++i) {
    EXPECT_NEAR(ukf.getState()(i), x0(i), 1e-4);
  }
}

TEST(UnscentedKalmanFilter, UKF_AngleWrapping_NearPi)
{
  Eigen::VectorXd x0(12);
  x0 << 1.0, 0.0, 2.0, 0.0, 0.3, 0.0, 3.0, 0.0, 0.2, 0.2, 0.0, 0.0;

  Eigen::MatrixXd P0 = createInitialCovariance();
  P0(6, 6) = 0.25;
  auto ukf = createTestUKF(0.033, x0, true, P0);

  ukf.predict();
  Eigen::VectorXd z(4);
  z << 1.0 - 0.2 * std::cos(3.0), 2.0 - 0.2 * std::sin(3.0), 0.3, 3.0;
  ukf.update(z);

  EXPECT_TRUE(ukf.getState().array().isFinite().all());
  EXPECT_TRUE(std::isfinite(ukf.getLastNIS()));
  EXPECT_NEAR(ukf.getState()(6), 3.0, 0.2);
}

TEST(UnscentedKalmanFilter, UKF_vs_EKF_LinearSystem)
{
  Eigen::VectorXd x0(12);
  x0 << 1.0, 0.0, 2.0, 0.0, 0.3, 0.0, 0.0, 0.0, 0.0, 0.2, 0.0, 0.0;

  Eigen::VectorXd z(4);
  z << 1.02, 1.99, 0.31, 0.01;

  auto ukf = createTestUKF(0.01, x0, true);
  auto ekf = createComparableEKF(0.01, x0, true);

  ukf.predict();
  ukf.update(z);
  ekf.predict();
  ekf.update(z);

  for (int i = 0; i < 12; ++i) {
    EXPECT_NEAR(ukf.getState()(i), ekf.getState()(i), 1e-3);
  }
}

TEST(UnscentedKalmanFilter, UKF_ResetPartialP)
{
  Eigen::VectorXd x0 = Eigen::VectorXd::Zero(12);
  auto ukf = createTestUKF(0.033, x0);

  ukf.resetPartialP({6}, 1.0);
  auto P = ukf.getPPost();

  EXPECT_NEAR(P(6, 6), 1.0, 1e-10);
  for (int i = 0; i < 12; ++i) {
    if (i != 6) {
      EXPECT_NEAR(P(6, i), 0.0, 1e-10);
      EXPECT_NEAR(P(i, 6), 0.0, 1e-10);
    }
  }
}

TEST(UnscentedKalmanFilter, UKF_NIS_Computation)
{
  Eigen::VectorXd x0(12);
  x0 << 1.0, 0.0, 2.0, 0.0, 0.3, 0.0, 0.0, 0.0, 0.2, 0.2, 0.0, 0.0;

  Eigen::VectorXd z(4);
  z << 1.0, 2.1, 0.4, 0.2;

  auto ukf = createTestUKF(0.033, x0);
  ukf.predict();
  ukf.update(z);

  EXPECT_TRUE(std::isfinite(ukf.getLastNIS()));
  EXPECT_GT(ukf.getLastNIS(), 0.0);
}

// 任务 6 QA 补充的 ±π 边界钉子（plan redundancy-cleanup.md §6 QA scenarios ii）。
// 两式在奇数倍 π 处语义不同：
//   - normalizeAnglePi（while 平移式）：3π - 2π 精确落到 π（M_PI 本身）。
//   - wrapAngle（atan2 式）：浮点 sin/cos 在奇数倍 π 处不精确，结果落在 π 的前一 ULP。
// 此断言钉死差异——若未来把两式误统一（wrapAngle 换成 while 式），本条必红。
TEST(CommonMath, AngleNormalization_PiBoundary)
{
  EXPECT_EQ(common::normalizeAnglePi(3.0 * M_PI), M_PI);
  EXPECT_EQ(common::normalizeAnglePi(-3.0 * M_PI), -M_PI);
  EXPECT_EQ(common::wrapAngle(3.0 * M_PI), std::nextafter(M_PI, 0.0));
  EXPECT_EQ(common::wrapAngle(-3.0 * M_PI), std::nextafter(-M_PI, 0.0));
  // ±π 本身两式一致（边界值钉死）
  EXPECT_EQ(common::wrapAngle(-M_PI), -M_PI);
  EXPECT_EQ(common::normalizeAnglePi(-M_PI), -M_PI);
  EXPECT_EQ(common::wrapAngle(M_PI), M_PI);
  EXPECT_EQ(common::normalizeAnglePi(M_PI), M_PI);
}
