// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// selectInitialVelocity: the MPC starts from its own previous command so that
// LIO velocity noise (measured ~0.05 m/s std while parked, spikes of 0.5-1.2
// m/s while the car is almost still) cannot feed back into the command. The
// measurement is only used on a cold start / after an interruption, and then
// only after a deadband and a plausibility check.

#include <gtest/gtest.h>

#include <limits>
#include <random>

#include "hero_mpc_controller/initial_velocity.hpp"

namespace {

using hero_mpc_controller::InitialVelocitySource;
using hero_mpc_controller::PlanarVelocity;
using hero_mpc_controller::selectInitialVelocity;
using hero_mpc_controller::sanitizeMeasuredVelocity;

constexpr double kInf = std::numeric_limits<double>::infinity();

TEST(InitialVelocity, NoHistoryStartsFromRest_WhenMeasurementIsOnlyNoise) {
  const auto r = selectInitialVelocity({0.05, -0.04, 0.0}, false,
                                       {9.0, 9.0, 9.0}, 0.0);
  EXPECT_EQ(r.source, InitialVelocitySource::measured_no_history);
  EXPECT_DOUBLE_EQ(r.velocity.vx, 0.0);
  EXPECT_DOUBLE_EQ(r.velocity.vy, 0.0);
}

TEST(InitialVelocity, NoHistoryKeepsARealMeasuredMotion) {
  const auto r = selectInitialVelocity({0.4, -0.1, 0.0}, false,
                                       {0.0, 0.0, 0.0}, 0.0);
  EXPECT_EQ(r.source, InitialVelocitySource::measured_no_history);
  EXPECT_DOUBLE_EQ(r.velocity.vx, 0.4);
  EXPECT_DOUBLE_EQ(r.velocity.vy, -0.1);
}

TEST(InitialVelocity, ColdStartRejectsALioSpike) {
  // max_vel 0.5 -> plausibility cap 0.75 m/s; a 1.2 m/s spike while the car
  // is parked must not become the starting velocity.
  const auto r = selectInitialVelocity({1.2, -0.08, 0.0}, false,
                                       {0.0, 0.0, 0.0}, 0.0, 0.0, 0.2, 0.75);
  EXPECT_DOUBLE_EQ(r.velocity.vx, 0.0);
  EXPECT_DOUBLE_EQ(r.velocity.vy, 0.0);
}

TEST(InitialVelocity, StaleHistoryStartsFromTheSanitizedMeasurement) {
  const auto at_rest = selectInitialVelocity({0.1, 0.0, 0.0}, true,
                                             {0.5, 0.0, 0.0}, 0.5);
  EXPECT_EQ(at_rest.source, InitialVelocitySource::measured_stale);
  EXPECT_DOUBLE_EQ(at_rest.velocity.vx, 0.0);

  const auto moving = selectInitialVelocity({0.35, 0.0, 0.0}, true,
                                            {0.5, 0.0, 0.0}, 0.5);
  EXPECT_DOUBLE_EQ(moving.velocity.vx, 0.35);
}

TEST(InitialVelocity, NegativeOrNanAgeIsTreatedAsStale) {
  EXPECT_EQ(selectInitialVelocity({0, 0, 0}, true, {0.5, 0, 0}, -0.01).source,
            InitialVelocitySource::measured_stale);
  EXPECT_EQ(selectInitialVelocity({0, 0, 0}, true, {0.5, 0, 0},
                                  std::numeric_limits<double>::quiet_NaN())
                .source,
            InitialVelocitySource::measured_stale);
}

TEST(InitialVelocity, NonFinitePreviousFallsBackToMeasurement) {
  const auto r = selectInitialVelocity({0.3, 0.0, 0.0}, true,
                                       {kInf, 0.0, 0.0}, 0.02);
  EXPECT_EQ(r.source, InitialVelocitySource::measured_no_history);
  EXPECT_DOUBLE_EQ(r.velocity.vx, 0.3);
}

TEST(InitialVelocity, PreviousCommandIsKeptDespiteMeasuredNoiseOrSpikes) {
  // Default: no divergence fallback. Opposite-direction LIO noise and a
  // 1.2 m/s spike must not reset a command that is building up.
  for (const PlanarVelocity &m :
       {PlanarVelocity{-0.24, -0.49, 0.0}, PlanarVelocity{0.10, 0.97, 0.0},
        PlanarVelocity{-1.23, -0.08, 0.0}, PlanarVelocity{0.0, 0.0, 0.0}}) {
    const auto r = selectInitialVelocity(m, true, {0.43, 0.25, 0.2}, 0.02, 0.0,
                                         0.2, 0.75);
    EXPECT_EQ(r.source, InitialVelocitySource::previous_command);
    EXPECT_DOUBLE_EQ(r.velocity.vx, 0.43);
    EXPECT_DOUBLE_EQ(r.velocity.vy, 0.25);
    EXPECT_DOUBLE_EQ(r.velocity.omega, 0.2);
  }
}

TEST(InitialVelocity, SlowChassisKeepsBuildingUpTheCommand) {
  // The chassis lags (static friction, firmware limit): the measurement stays
  // near zero while the command climbs. It must keep integrating instead of
  // being reset to the near-zero measurement every cycle.
  PlanarVelocity command{0.0, 0.0, 0.0};
  for (int i = 0; i < 50; ++i) {
    const PlanarVelocity measured{0.02, -0.01, 0.0};
    const auto r = selectInitialVelocity(measured, true, command, 0.02);
    ASSERT_EQ(r.source, InitialVelocitySource::previous_command) << i;
    command = r.velocity;
    command.vx += 0.01;  // what the MPC adds each cycle
  }
  EXPECT_NEAR(command.vx, 0.5, 1e-9);
}

TEST(InitialVelocity, DivergenceFallbackCanStillBeEnabled) {
  const auto on = selectInitialVelocity({0.0, 0.0, 0.0}, true,
                                        {1.5, 0.0, 0.0}, 0.02, 1.0);
  EXPECT_EQ(on.source, InitialVelocitySource::measured_diverged);
  EXPECT_DOUBLE_EQ(on.velocity.vx, 0.0);
  const auto off = selectInitialVelocity({0.0, 0.0, 0.0}, true,
                                         {1.5, 0.0, 0.0}, 0.02);
  EXPECT_EQ(off.source, InitialVelocitySource::previous_command);
}

TEST(InitialVelocity, NonFiniteMeasurementDoesNotDiscardTheCommand) {
  const auto r = selectInitialVelocity(
      {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}, true,
      {0.4, 0.0, 0.0}, 0.02, 0.35);
  EXPECT_EQ(r.source, InitialVelocitySource::previous_command);
  EXPECT_DOUBLE_EQ(r.velocity.vx, 0.4);
}

TEST(InitialVelocity, SanitizeKeepsAngularRateAndZerosNonFiniteLinear) {
  const auto r = sanitizeMeasuredVelocity({kInf, 0.0, 1.1}, 0.2, 0.75);
  EXPECT_DOUBLE_EQ(r.vx, 0.0);
  EXPECT_DOUBLE_EQ(r.omega, 1.1);
}

TEST(InitialVelocity, ParkedRobotWithMeasuredNoiseNeverEntersTheLoop) {
  std::mt19937 rng(12345);
  std::normal_distribution<double> noise(0.0, 0.05);
  PlanarVelocity previous{0.0, 0.0, 0.0};
  for (int i = 0; i < 2000; ++i) {
    const PlanarVelocity measured{noise(rng), noise(rng), 0.0};
    const auto r = selectInitialVelocity(measured, true, previous, 0.02);
    ASSERT_EQ(r.source, InitialVelocitySource::previous_command) << i;
    ASSERT_DOUBLE_EQ(r.velocity.vx, 0.0) << i;
    ASSERT_DOUBLE_EQ(r.velocity.vy, 0.0) << i;
    previous = r.velocity;
  }
}

}  // namespace
