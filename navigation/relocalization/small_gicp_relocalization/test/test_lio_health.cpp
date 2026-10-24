// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include <cmath>
#include <limits>
#include <random>

#include <gtest/gtest.h>

#include "small_gicp_relocalization/lio_health.hpp"
#include "small_gicp_relocalization/pose2.hpp"

namespace small_gicp_relocalization
{
namespace
{

Eigen::Isometry3d pose(double x, double y, double yaw)
{
  return toIsometry(Pose2{x, y, yaw});
}

// Circle of radius r driven at `speed` (yaw rate = speed / r), centered so the
// path starts at (r, 0) away from the origin: LIO started elsewhere.
Eigen::Isometry3d circlePose(double t, double speed, double radius)
{
  const double w = speed / radius;
  return pose(
    10.0 + radius * std::sin(w * t), 10.0 + radius * (1.0 - std::cos(w * t)), w * t);
}

TEST(LioHealth, NoFalsePositivesOnSmoothMotion)
{
  for (double hz : {10.0, 50.0, 200.0}) {
    LioHealth health;
    const double dt = 1.0 / hz;
    for (int i = 0; i < static_cast<int>(30.0 * hz); ++i) {
      const double t = i * dt;
      EXPECT_EQ(health.addSample(t, circlePose(t, 4.5, 3.0)), LioEvent::kNone) << hz << " " << i;
      EXPECT_FALSE(health.velocityFaultActive());
    }
    EXPECT_EQ(health.restartCount(), 0);
  }
}

TEST(LioHealth, NoFalsePositivesWithMeasurementNoise)
{
  std::mt19937 gen(7);
  std::normal_distribution<double> noise(0.0, 0.003);
  LioHealth health;
  for (int i = 0; i < 3000; ++i) {
    const double t = i * 0.01;
    Eigen::Isometry3d p = circlePose(t, 3.0, 4.0);
    p.translation() += Eigen::Vector3d(noise(gen), noise(gen), 0.0);
    EXPECT_EQ(health.addSample(t, p), LioEvent::kNone) << i;
  }
}

TEST(LioHealth, StopAndGoDoesNotTrigger)
{
  LioHealth health;
  double x = 5.0;
  for (int i = 0; i < 1000; ++i) {
    const double t = i * 0.02;
    const double v = (i / 100) % 2 == 0 ? 3.0 : 0.0;
    x += v * 0.02;
    EXPECT_EQ(health.addSample(t, pose(x, 5.0, 0.0)), LioEvent::kNone);
  }
}

TEST(LioHealth, LinearSpeedFaultOnSustainedOverspeed)
{
  LioHealth health;
  double x = 5.0;
  LioEvent event = LioEvent::kNone;
  int fault_at = -1;
  for (int i = 0; i < 100; ++i) {
    const double t = i * 0.02;
    x += (i < 20 ? 3.0 : 12.0) * 0.02;  // 12 m/s from sample 20
    const LioEvent e = health.addSample(t, pose(x, 5.0, 0.0));
    if (e != LioEvent::kNone && fault_at < 0) {
      event = e;
      fault_at = i;
    }
  }
  EXPECT_EQ(event, LioEvent::kVelocityFault);
  EXPECT_GE(fault_at, 20);
  EXPECT_LT(fault_at, 40);
}

TEST(LioHealth, YawRateFault)
{
  LioHealth health;
  LioEvent event = LioEvent::kNone;
  for (int i = 0; i < 100; ++i) {
    const double t = i * 0.01;
    const double yaw = i < 30 ? 0.5 * t : 0.15 + 30.0 * (t - 0.3);  // 30 rad/s afterwards
    const LioEvent e = health.addSample(t, pose(5.0, 5.0, yaw));
    if (e != LioEvent::kNone) {
      event = e;
      break;
    }
  }
  EXPECT_EQ(event, LioEvent::kVelocityFault);
  EXPECT_TRUE(health.velocityFaultActive());
  EXPECT_GT(health.windowYawRate(), 20.0);
}

TEST(LioHealth, FastSpinBelowLimitIsNotAFault)
{
  LioHealth health;
  for (int i = 0; i < 500; ++i) {
    const double t = i * 0.01;
    // 15 rad/s wraps many times; unwrapping must handle it.
    EXPECT_EQ(health.addSample(t, pose(5.0, 5.0, 15.0 * t)), LioEvent::kNone) << i;
  }
}

TEST(LioHealth, SingleSampleJitterIsIgnored)
{
  LioHealth health;
  for (int i = 0; i < 300; ++i) {
    const double t = i * 0.01;
    double x = 5.0 + 3.0 * t;
    if (i == 150) {
      x += 2.5;  // one wild sample, window speed would read ~15 m/s
    }
    EXPECT_EQ(health.addSample(t, pose(x, 5.0, 0.0)), LioEvent::kNone) << i;
  }
}

TEST(LioHealth, SingleSampleJitterTriggersWithoutConfirmation)
{
  LioHealthParams p;
  p.velocity_confirm_samples = 1;
  LioHealth health(p);
  bool faulted = false;
  for (int i = 0; i < 300; ++i) {
    const double t = i * 0.01;
    double x = 5.0 + 3.0 * t;
    if (i == 150) {
      x += 2.5;
    }
    faulted |= health.addSample(t, pose(x, 5.0, 0.0)) == LioEvent::kVelocityFault;
  }
  EXPECT_TRUE(faulted);
}

TEST(LioHealth, TeleportIsFlaggedOnceAndClearsAfterTheWindow)
{
  LioHealth health;
  int faults = 0;
  for (int i = 0; i < 200; ++i) {
    const double t = i * 0.01;
    const double x = 5.0 + 1.0 * t + (i >= 100 ? 5.0 : 0.0);  // 5 m jump, then normal
    if (health.addSample(t, pose(x, 5.0, 0.0)) == LioEvent::kVelocityFault) {
      ++faults;
    }
    if (i == 101) {
      EXPECT_TRUE(health.velocityFaultActive());
    }
  }
  EXPECT_EQ(faults, 1);
  EXPECT_FALSE(health.velocityFaultActive());
}

TEST(LioHealth, RestartWhenOdomJumpsBackToOrigin)
{
  LioHealth health;
  for (int i = 0; i < 50; ++i) {
    health.addSample(i * 0.02, pose(5.0 + 0.05 * i, 3.0, 0.2));
  }
  EXPECT_EQ(health.addSample(1.0, pose(0.05, 0.02, 0.0)), LioEvent::kRestart);
  EXPECT_EQ(health.restartCount(), 1);
  // Continues normally from the new origin; no velocity fault from the jump.
  for (int i = 1; i < 100; ++i) {
    EXPECT_EQ(health.addSample(1.0 + i * 0.02, pose(0.05 + 0.05 * i, 0.02, 0.0)),
      LioEvent::kNone);
  }
  EXPECT_FALSE(health.velocityFaultActive());
}

TEST(LioHealth, NoRestartWhenRobotSimplyDrivesNearTheOrigin)
{
  LioHealth health;
  // Starts at the origin, moves out and back in slowly: never > 1 m away
  // before arriving near the origin.
  for (int i = 0; i < 200; ++i) {
    const double t = i * 0.05;
    EXPECT_EQ(health.addSample(t, pose(0.8 * std::sin(0.5 * t), 0.0, 0.0)), LioEvent::kNone);
  }
  EXPECT_EQ(health.restartCount(), 0);
}

TEST(LioHealth, NoRestartWhenLandingOutsideTheOriginRadius)
{
  LioHealth health;
  health.addSample(0.0, pose(8.0, 0.0, 0.0));
  health.addSample(0.1, pose(8.1, 0.0, 0.0));
  EXPECT_NE(health.addSample(0.2, pose(0.5, 0.0, 0.0)), LioEvent::kRestart);
}

TEST(LioHealth, RestartWhenTimeGoesBackwards)
{
  LioHealth health;
  health.addSample(100.0, pose(5.0, 0.0, 0.0));
  health.addSample(100.1, pose(5.1, 0.0, 0.0));
  EXPECT_EQ(health.addSample(3.0, pose(5.2, 0.0, 0.0)), LioEvent::kRestart);
  EXPECT_EQ(health.addSample(3.1, pose(5.3, 0.0, 0.0)), LioEvent::kNone);
  EXPECT_FALSE(health.isStale(3.2));
}

TEST(LioHealth, DuplicateAndTinyReorderedStampsAreIgnored)
{
  LioHealth health;
  health.addSample(1.0, pose(5.0, 0.0, 0.0));
  EXPECT_EQ(health.addSample(1.0, pose(5.0, 0.0, 0.0)), LioEvent::kNone);
  EXPECT_EQ(health.addSample(1.0 - 1e-6, pose(5.0, 0.0, 0.0)), LioEvent::kNone);
  EXPECT_EQ(health.restartCount(), 0);
}

TEST(LioHealth, RestartOnIdentityReset)
{
  LioHealth health;
  health.addSample(0.0, pose(0.4, 0.2, 0.1));  // close to origin: not a distance-based restart
  health.addSample(0.1, pose(0.5, 0.2, 0.1));
  EXPECT_EQ(health.addSample(0.2, Eigen::Isometry3d::Identity()), LioEvent::kRestart);
}

TEST(LioHealth, IdentityStreamAtStartIsNotARestart)
{
  LioHealth health;
  for (int i = 0; i < 20; ++i) {
    EXPECT_EQ(health.addSample(i * 0.1, Eigen::Isometry3d::Identity()), LioEvent::kNone);
  }
  EXPECT_EQ(health.restartCount(), 0);
}

TEST(LioHealth, NonFinitePoseIsDivergenceAndDropped)
{
  LioHealth health;
  health.addSample(0.0, pose(5.0, 0.0, 0.0));
  Eigen::Isometry3d bad = pose(5.0, 0.0, 0.0);
  bad.translation().x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(health.addSample(0.1, bad), LioEvent::kDivergence);
  EXPECT_EQ(health.addSample(std::numeric_limits<double>::infinity(), pose(5, 0, 0)),
    LioEvent::kDivergence);
  EXPECT_EQ(health.addSample(0.2, pose(5.1, 0.0, 0.0)), LioEvent::kNone);
}

TEST(LioHealth, StaleDetection)
{
  LioHealth health;
  EXPECT_TRUE(health.isStale(0.0));  // no data is stale
  EXPECT_FALSE(health.hasSamples());
  health.addSample(10.0, pose(5.0, 0.0, 0.0));
  EXPECT_TRUE(health.hasSamples());
  EXPECT_FALSE(health.isStale(10.0));
  EXPECT_FALSE(health.isStale(10.9));
  EXPECT_FALSE(health.isStale(11.0));
  EXPECT_TRUE(health.isStale(11.01));
  health.addSample(12.0, pose(5.1, 0.0, 0.0));
  EXPECT_FALSE(health.isStale(12.5));
  health.reset();
  EXPECT_TRUE(health.isStale(12.5));
}

TEST(LioHealth, ConsumeMotionAccumulatesDistanceYawAndTime)
{
  LioHealth health;
  for (int i = 0; i <= 10; ++i) {
    // 1 m/s along x, yaw swings back and forth by +-0.1
    health.addSample(i * 0.1, pose(5.0 + 0.1 * i, 2.0, (i % 2 == 0) ? 0.0 : 0.1));
  }
  LioMotion m = health.consumeMotion();
  EXPECT_NEAR(m.distance_m, 1.0, 1e-12);
  EXPECT_NEAR(m.dyaw_rad, 10 * 0.1, 1e-12);  // absolute changes add up
  EXPECT_NEAR(m.dt_s, 1.0, 1e-12);
  // Accumulators were reset.
  m = health.consumeMotion();
  EXPECT_EQ(m.distance_m, 0.0);
  EXPECT_EQ(m.dyaw_rad, 0.0);
  EXPECT_EQ(m.dt_s, 0.0);
  health.addSample(1.1, pose(6.1, 2.0, 0.0));
  EXPECT_NEAR(health.consumeMotion().distance_m, 0.1, 1e-12);
}

TEST(LioHealth, ConsumeMotionHandlesYawWrap)
{
  LioHealth health;
  health.addSample(0.0, pose(5.0, 0.0, 3.1));
  health.addSample(0.1, pose(5.0, 0.0, -3.1));  // short way round: 0.083 rad
  EXPECT_NEAR(health.consumeMotion().dyaw_rad, 2.0 * 3.14159265358979323846 - 6.2, 1e-9);
}

TEST(LioHealth, ConsumeMotionSkipsRestartAndImplausibleSteps)
{
  LioHealth health;
  health.addSample(0.0, pose(5.0, 0.0, 0.0));
  health.addSample(0.1, pose(5.1, 0.0, 0.0));
  health.addSample(0.2, pose(0.0, 0.0, 0.0));  // restart: not a 5 m drive
  health.addSample(0.3, pose(0.1, 0.0, 0.0));
  EXPECT_NEAR(health.consumeMotion().distance_m, 0.2, 1e-12);
  health.addSample(0.4, pose(50.0, 0.0, 0.0));  // 500 m/s step
  EXPECT_NEAR(health.consumeMotion().distance_m, 0.0, 1e-12);
}

TEST(LioHealth, RestartRecoverySeedPlacesRobotAtLastTrustedPose)
{
  const Eigen::Isometry3d last_map_base = pose(12.0, -3.0, 1.2);
  const Eigen::Isometry3d new_odom_base = pose(0.1, -0.05, 0.02);
  const Eigen::Isometry3d seed = restartRecoverySeed(last_map_base, new_odom_base);
  EXPECT_LT(((seed * new_odom_base).matrix() - last_map_base.matrix()).norm(), 1e-12);
  const Pose2 p = fromIsometry(seed * new_odom_base);
  EXPECT_NEAR(p.x, 12.0, 1e-12);
  EXPECT_NEAR(p.y, -3.0, 1e-12);
  EXPECT_NEAR(p.yaw, 1.2, 1e-12);
}

TEST(LioHealth, RestartRecoverySeedWithIdentityOdomIsTheLastBasePose)
{
  const Eigen::Isometry3d last_map_base = pose(1.0, 2.0, 0.3);
  const Eigen::Isometry3d seed = restartRecoverySeed(last_map_base, Eigen::Isometry3d::Identity());
  EXPECT_LT((seed.matrix() - last_map_base.matrix()).norm(), 1e-12);
}

}  // namespace
}  // namespace small_gicp_relocalization
