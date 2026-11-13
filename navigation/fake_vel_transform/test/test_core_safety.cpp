// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <array>
#include <cfenv>
#include <chrono>
#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "fake_vel_transform/velocity_transform_core.hpp"

namespace {
using namespace std::chrono_literals;
using fake_vel_transform::Quaternion;
using fake_vel_transform::SteadyTime;
using fake_vel_transform::TransformConfig;
using fake_vel_transform::TransformStatus;
using fake_vel_transform::TwistInput;
using fake_vel_transform::VelocityTransformCore;

const TransformConfig kConfig{"map", "base_link", 1.0, 2.0,
                              50ms,  80ms,        0.0, true, ""};
const Quaternion kIdentity{0.0, 0.0, 0.0, 1.0};
const TwistInput kCommand{0.5, 0.25, 0.0, 0.0, 0.0, 0.2};

void expect_positive_zero(const fake_vel_transform::TwistOutput &output) {
  const std::array<double, 6> values{output.linear_x,  output.linear_y,
                                     output.linear_z,  output.angular_x,
                                     output.angular_y, output.angular_z};
  for (const double value : values) {
    EXPECT_DOUBLE_EQ(value, 0.0);
    EXPECT_FALSE(std::signbit(value));
  }
}

VelocityTransformCore ready_core(const SteadyTime now = SteadyTime{}) {
  VelocityTransformCore core(kConfig);
  core.update_command(kCommand, now);
  core.update_odometry("map", "base_link", kIdentity, now);
  core.update_plan("map", {kIdentity}, now);
  return core;
}

TEST(VelocityTransformCore, FailsClosedForMissingAndIndependentlyStaleInputs) {
  // Given: progressively complete state and independent receipt ages.
  const SteadyTime start{};
  VelocityTransformCore missing(kConfig);
  const auto no_command = missing.evaluate(start);
  missing.update_command(kCommand, start);
  const auto no_odometry = missing.evaluate(start);
  missing.update_odometry("map", "base_link", kIdentity, start);
  const auto no_plan = missing.evaluate(start);
  auto stale_command = ready_core(start);
  auto stale_odometry = ready_core(start);
  stale_odometry.update_command(kCommand, start + 40ms);
  stale_odometry.update_plan("map", {kIdentity}, start + 40ms);
  auto stale_plan = ready_core(start);
  stale_plan.update_command(kCommand, start + 60ms);
  stale_plan.update_odometry("map", "base_link", kIdentity, start + 60ms);

  // When/Then: every absent or stale dependency yields exact positive zero.
  EXPECT_EQ(no_command.status, TransformStatus::missing_command);
  EXPECT_EQ(no_odometry.status, TransformStatus::missing_odometry);
  EXPECT_EQ(no_plan.status, TransformStatus::missing_plan);
  EXPECT_EQ(stale_command.evaluate(start + 51ms).status,
            TransformStatus::stale_command);
  EXPECT_EQ(stale_odometry.evaluate(start + 81ms).status,
            TransformStatus::stale_odometry);
  EXPECT_EQ(stale_plan.evaluate(start + 81ms).status,
            TransformStatus::stale_plan);
  expect_positive_zero(stale_plan.evaluate(start + 81ms).output);
}

TEST(VelocityTransformCore, RejectsNonfiniteCommandsFramesAndQuaternions) {
  // Given: invalid command, frame, quaternion, and spin boundaries.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  auto command = ready_core();
  command.update_command({0.0, 0.0, nan, 0.0, 0.0, 0.0}, SteadyTime{});
  auto odometry = ready_core();
  odometry.update_odometry("odom", "base_link", kIdentity, SteadyTime{});
  auto plan = ready_core();
  plan.update_plan("map", {{0.0, 0.0, 0.0, 0.0}}, SteadyTime{});
  auto spin = ready_core();
  spin.update_spin(std::numeric_limits<double>::infinity());

  // When/Then: each boundary reports its typed fault and exact zero.
  EXPECT_EQ(command.evaluate(SteadyTime{}).status,
            TransformStatus::invalid_command);
  EXPECT_EQ(odometry.evaluate(SteadyTime{}).status,
            TransformStatus::invalid_odometry);
  EXPECT_EQ(plan.evaluate(SteadyTime{}).status, TransformStatus::invalid_plan);
  EXPECT_EQ(spin.evaluate(SteadyTime{}).status, TransformStatus::invalid_spin);
  expect_positive_zero(command.evaluate(SteadyTime{}).output);
}

TEST(VelocityTransformCore, RejectsQuaternionsOutsideNearUnitTolerance) {
  // Given: finite quaternions that are zero, tiny, denormal, huge, or non-unit.
  const double denormal = std::numeric_limits<double>::denorm_min();
  const double tiny = std::numeric_limits<double>::min();
  const double huge = std::numeric_limits<double>::max();
  const std::array<Quaternion, 5> invalid{{
      {0.0, 0.0, 0.0, 0.0},
      {0.0, 0.0, 0.0, denormal},
      {0.0, 0.0, 0.0, tiny},
      {0.0, 0.0, 0.0, huge},
      {0.0, 0.0, 0.0, 2.0},
  }};

  // When/Then: odometry and path reject each value at their exact boundary.
  for (const auto &quaternion : invalid) {
    auto odometry = ready_core();
    odometry.update_odometry("map", "base_link", quaternion, SteadyTime{});
    EXPECT_EQ(odometry.evaluate(SteadyTime{}).status,
              TransformStatus::invalid_odometry);
    auto plan = ready_core();
    plan.update_plan("map", {quaternion}, SteadyTime{});
    EXPECT_EQ(plan.evaluate(SteadyTime{}).status,
              TransformStatus::invalid_plan);
  }
}

TEST(VelocityTransformCore, EnforcesQuaternionToleranceAtNextafterBoundaries) {
  // Given: nominal, inside, outward-envelope, and beyond-envelope values.
  constexpr double tolerance = 1e-6;
  const double nominal_lower = 1.0 - tolerance;
  const double nominal_upper = 1.0 + tolerance;
  const double envelope_lower = std::nextafter(nominal_lower, 0.0);
  const double envelope_upper =
      std::nextafter(nominal_upper, std::numeric_limits<double>::infinity());
  const std::array<double, 6> accepted{{
      nominal_lower,
      nominal_upper,
      std::nextafter(nominal_lower, 1.0),
      std::nextafter(nominal_upper, 1.0),
      envelope_lower,
      envelope_upper,
  }};
  const std::array<double, 2> rejected{{
      std::nextafter(envelope_lower, 0.0),
      std::nextafter(envelope_upper, std::numeric_limits<double>::infinity()),
  }};

  // When/Then: the inclusive one-ULP envelope is symmetric at both edges.
  for (const double value : accepted) {
    SCOPED_TRACE(value);
    auto core = ready_core();
    core.update_odometry("map", "base_link", {0.0, 0.0, 0.0, value},
                         SteadyTime{});
    EXPECT_EQ(core.evaluate(SteadyTime{}).status, TransformStatus::ready);
  }
  for (const double value : rejected) {
    SCOPED_TRACE(value);
    auto core = ready_core();
    core.update_plan("map", {{0.0, 0.0, 0.0, value}}, SteadyTime{});
    EXPECT_EQ(core.evaluate(SteadyTime{}).status,
              TransformStatus::invalid_plan);
  }
}

TEST(VelocityTransformCore, SaturatesBeforePlanarAndAngularArithmetic) {
  // Given: maximum finite planar and angular inputs with a nonzero rotation.
  const double maximum = std::numeric_limits<double>::max();
  VelocityTransformCore core(kConfig);
  core.update_command({maximum, maximum, 0.0, 0.0, 0.0, maximum}, SteadyTime{});
  core.update_odometry("map", "base_link", kIdentity, SteadyTime{});
  core.update_plan("map", {{0.0, 0.0, std::sin(0.25), std::cos(0.25)}},
                   SteadyTime{});
  core.update_spin(-1.0);
  std::feclearexcept(FE_ALL_EXCEPT);

  // When: the command is evaluated under floating-environment observation.
  const auto result = core.evaluate(SteadyTime{});
  const int raised = std::fetestexcept(FE_OVERFLOW | FE_INVALID);

  // Then: saturation is finite and no unsafe arithmetic exception occurred.
  EXPECT_EQ(raised, 0);
  EXPECT_EQ(result.status, TransformStatus::ready);
  EXPECT_TRUE(std::isfinite(result.output.linear_x));
  EXPECT_TRUE(std::isfinite(result.output.linear_y));
  EXPECT_LE(std::hypot(result.output.linear_x, result.output.linear_y),
            kConfig.max_linear);
  EXPECT_DOUBLE_EQ(result.output.angular_z, kConfig.max_angular);
}

TEST(VelocityTransformCore, RecoversOnlyAfterAllStateIsFreshAndValid) {
  // Given: stale complete state followed by one-at-a-time refreshes.
  const SteadyTime start{};
  auto core = ready_core(start);
  ASSERT_EQ(core.evaluate(start + 100ms).status,
            TransformStatus::stale_command);

  // When: command, odometry, and plan are refreshed in order.
  core.update_command(kCommand, start + 100ms);
  EXPECT_NE(core.evaluate(start + 100ms).status, TransformStatus::ready);
  core.update_odometry("map", "base_link", kIdentity, start + 100ms);
  EXPECT_NE(core.evaluate(start + 100ms).status, TransformStatus::ready);
  core.update_plan("map", {kIdentity}, start + 100ms);
  const auto recovered = core.evaluate(start + 100ms);

  // Then: nonzero output resumes only after every dependency is valid.
  EXPECT_EQ(recovered.status, TransformStatus::ready);
  EXPECT_DOUBLE_EQ(recovered.output.linear_x, 0.5);
}

TEST(VelocityTransformCore, RejectsInvalidConfigurationBoundaries) {
  // Given: invalid frame, limit, timeout, and static-spin configurations.
  const std::array<TransformConfig, 4> invalid{{
      {"/map", "base_link", 1.0, 2.0, 50ms, 80ms, 0.0, true, ""},
      {"map", "base_link", 2.5, 2.0, 50ms, 80ms, 0.0, true, ""},
      {"map", "base_link", 1.0, 2.0, 0ms, 80ms, 0.0, true, ""},
      {"map", "base_link", 1.0, 2.0, 50ms, 80ms, 2.1, true, ""},
  }};

  // When/Then: no invalid configuration enters the core state machine.
  for (const auto &settings : invalid) {
    EXPECT_TRUE(
        std::holds_alternative<fake_vel_transform::TransformConfigError>(
            fake_vel_transform::make_transform_config(settings)));
  }
}

TEST(VelocityTransformCore, OdometryFrameDefaultsToMapFrame) {
  // Given: a config with an empty odometry_frame (all legacy call sites).
  VelocityTransformCore core(kConfig);
  const SteadyTime now{};
  core.update_command(kCommand, now);
  core.update_odometry("map", "base_link", kIdentity, now);
  core.update_plan("map", {kIdentity}, now);

  // When/Then: odometry in the map frame validates; the odom frame rejects.
  EXPECT_EQ(core.evaluate(now).status, TransformStatus::ready);
  core.update_odometry("odom", "base_link", kIdentity, now);
  EXPECT_EQ(core.evaluate(now).status, TransformStatus::invalid_odometry);
}

TEST(VelocityTransformCore, OdometryFrameSplitsFromPlanFrame) {
  // Given: relocalization mode: odometry drifts in odom, plan stays in map.
  const TransformConfig reloc{"map", "base_link", 1.0, 2.0,
                              50ms, 80ms,         0.0, true,
                              "odom"};
  VelocityTransformCore core(reloc);
  const SteadyTime now{};
  core.update_command(kCommand, now);
  core.update_odometry("odom", "base_link", kIdentity, now);
  core.update_plan("map", {kIdentity}, now);

  // When/Then: the mixed-frame configuration is ready, and a map-frame
  // odometry (the no-relocalization case) now rejects.
  EXPECT_EQ(core.evaluate(now).status, TransformStatus::ready);
  core.update_odometry("map", "base_link", kIdentity, now);
  EXPECT_EQ(core.evaluate(now).status, TransformStatus::invalid_odometry);
}

TEST(VelocityTransformCore, RejectsInvalidOdometryFrame) {
  // Given: odometry_frame equal to the base frame is invalid.
  const TransformConfig invalid{"map", "base_link", 1.0, 2.0,
                                50ms, 80ms,         0.0, true,
                                "base_link"};
  EXPECT_TRUE(
      std::holds_alternative<fake_vel_transform::TransformConfigError>(
          fake_vel_transform::make_transform_config(invalid)));
}

TEST(VelocityTransformCore, ExpiredSpinCannotContinueWithFreshNavigation) {
  VelocityTransformCore core(kConfig);
  const SteadyTime start{};
  core.update_spin(0.5, start);
  core.update_odometry("map", "base_link", kIdentity, start + 250ms);
  core.update_plan("map", {kIdentity}, start + 250ms);
  core.update_command(kCommand, start + 250ms);
  EXPECT_EQ(core.evaluate(start + 250ms).status, TransformStatus::stale_spin);
  expect_positive_zero(core.evaluate(start + 250ms).output);
  core.update_spin(0.5, start + 250ms);
  EXPECT_EQ(core.evaluate(start + 250ms).status, TransformStatus::ready);
}

} // namespace
