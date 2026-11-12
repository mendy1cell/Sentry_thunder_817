// T6 ported gtest: rm_vision_ws armor_tracker test_integration.cpp (ROS stripped).
// Source: /home/ben/VSG/reference/rm_vision_ws/src/rm_auto_aim/armor_tracker/test/test_integration.cpp
// The test body is the original — only the include paths changed.

#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <cmath>

#include "armor_tracker/extended_kalman_filter.hpp"
#include "armor_tracker/tracker.hpp"
#include "armor_tracker/unscented_kalman_filter.hpp"

using namespace rm_auto_aim;

namespace
{

ExtendedKalmanFilter createMinimalEKF()
{
  auto f = [](const Eigen::VectorXd & x) { return x; };
  auto h = [](const Eigen::VectorXd & x) -> Eigen::VectorXd {
    Eigen::VectorXd z(4);
    z << x(0), x(2), x(4), x(6);
    return z;
  };
  auto j_f = [](const Eigen::VectorXd &) -> Eigen::MatrixXd {
    return Eigen::MatrixXd::Identity(12, 12);
  };
  auto j_h = [](const Eigen::VectorXd &) -> Eigen::MatrixXd {
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(4, 12);
    H(0, 0) = 1.0;
    H(1, 2) = 1.0;
    H(2, 4) = 1.0;
    H(3, 6) = 1.0;
    return H;
  };
  auto u_q = []() { return Eigen::MatrixXd::Identity(12, 12) * 0.01; };
  auto u_r = [](const Eigen::VectorXd &) { return Eigen::MatrixXd::Identity(4, 4) * 0.01; };
  Eigen::MatrixXd P0 = Eigen::MatrixXd::Identity(12, 12);
  return ExtendedKalmanFilter(f, h, j_f, j_h, u_q, u_r, P0);
}

UnscentedKalmanFilter createMinimalUKF()
{
  auto f = [](const Eigen::VectorXd & x) { return x; };
  auto h = [](const Eigen::VectorXd & x) -> Eigen::VectorXd {
    Eigen::VectorXd z(4);
    z << x(0), x(2), x(4), x(6);
    return z;
  };
  auto u_q = []() { return Eigen::MatrixXd::Identity(12, 12) * 0.01; };
  auto u_r = [](const Eigen::VectorXd &) { return Eigen::MatrixXd::Identity(4, 4) * 0.01; };
  Eigen::MatrixXd P0 = Eigen::MatrixXd::Identity(12, 12);
  return UnscentedKalmanFilter(f, h, u_q, u_r, P0);
}

Eigen::VectorXd createState()
{
  Eigen::VectorXd x(12);
  x << 1.0, 0.5, 2.0, 0.3, 0.3, 0.1, 0.0, 0.2, 0.2, 0.2, 0.0, 0.0;
  return x;
}

}  // namespace

TEST(Integration, EKF_vs_UKF_ConsistentPrediction)
{
  auto ekf = createMinimalEKF();
  auto ukf = createMinimalUKF();
  const auto x0 = createState();

  ekf.setState(x0);
  ukf.setState(x0);

  ekf.predict();
  ukf.predict();

  for (int i = 0; i < 12; ++i) {
    EXPECT_NEAR(ekf.getState()(i), ukf.getState()(i), 1e-3);
  }
}

TEST(Integration, Tracker_DefaultEKF_Construction)
{
  Tracker tracker(0.5, 1.0, 0.2, 0.012);
  tracker.filter_ = createMinimalEKF();

  const Eigen::VectorXd x0 = Eigen::VectorXd::Zero(12);
  tracker.filterSetState(x0);
  tracker.filterPredict();

  EXPECT_TRUE(tracker.filterGetState().array().isFinite().all());
}

TEST(Integration, Tracker_UKF_Construction)
{
  Tracker tracker(0.5, 1.0, 0.2, 0.012);
  tracker.filter_ = createMinimalUKF();

  const Eigen::VectorXd x0 = Eigen::VectorXd::Zero(12);
  tracker.filterSetState(x0);
  tracker.filterPredict();

  EXPECT_TRUE(tracker.filterGetState().array().isFinite().all());
}

TEST(Integration, NIS_AvailableOnBothFilters)
{
  auto ekf = createMinimalEKF();
  auto ukf = createMinimalUKF();

  const Eigen::VectorXd x0 = Eigen::VectorXd::Zero(12);
  Eigen::VectorXd z(4);
  z << 0.1, 0.2, 0.3, 0.0;

  ekf.setState(x0);
  ekf.predict();
  ekf.update(z);

  ukf.setState(x0);
  ukf.predict();
  ukf.update(z);

  EXPECT_GE(ekf.getLastNIS(), 0.0);
  EXPECT_GE(ukf.getLastNIS(), 0.0);
  EXPECT_TRUE(std::isfinite(ekf.getLastNIS()));
  EXPECT_TRUE(std::isfinite(ukf.getLastNIS()));
}
