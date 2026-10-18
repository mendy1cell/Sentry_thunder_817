// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <chrono>
#include <cmath>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

#include "fake_vel_transform/velocity_transform_core.hpp"

namespace {
using namespace std::chrono_literals;
using fake_vel_transform::Quaternion;
using fake_vel_transform::SteadyTime;
using fake_vel_transform::TransformConfig;
using fake_vel_transform::TwistInput;
using fake_vel_transform::VelocityTransformCore;

constexpr double kPi = 3.14159265358979323846;

Quaternion yaw(const double angle) {
  return {0.0, 0.0, std::sin(angle / 2.0), std::cos(angle / 2.0)};
}

TransformConfig config(const bool forward = true, const double spin = 0.0) {
  return {"map", "base_link", 2.0, 2.8, 100ms, 100ms, spin, forward, ""};
}

VelocityTransformCore ready_core(const double robot_yaw, const double plan_yaw,
                                 const TwistInput &command,
                                 const TransformConfig &settings = config()) {
  VelocityTransformCore core(settings);
  const SteadyTime now{};
  core.update_odometry("map", "base_link", yaw(robot_yaw), now);
  core.update_plan("map", {yaw(0.1), yaw(plan_yaw), yaw(-0.2), yaw(0.3)}, now);
  core.update_command(command, now);
  return core;
}

TEST(VelocityTransformCore, PreservesEvidencedQuarterPlanRotationPolicy) {
  // Given: the legacy quarter-plan index and cardinal relative yaws.
  const TwistInput command{1.0, 0.0, 9.0, 8.0, 7.0, 0.4};
  const auto zero = ready_core(0.0, 0.0, command).evaluate(SteadyTime{});
  const auto positive =
      ready_core(0.0, kPi / 2.0, command).evaluate(SteadyTime{});
  const auto negative =
      ready_core(0.0, -kPi / 2.0, command).evaluate(SteadyTime{});

  // When/Then: angle_diff is negative current_angle and only x/y/z-yaw pass.
  EXPECT_DOUBLE_EQ(zero.output.linear_x, 1.0);
  EXPECT_DOUBLE_EQ(zero.output.linear_y, 0.0);
  EXPECT_NEAR(positive.output.linear_x, 0.0, 1e-12);
  EXPECT_NEAR(positive.output.linear_y, 1.0, 1e-12);
  EXPECT_NEAR(negative.output.linear_x, 0.0, 1e-12);
  EXPECT_NEAR(negative.output.linear_y, -1.0, 1e-12);
  EXPECT_DOUBLE_EQ(zero.output.angular_z, 0.4);
  EXPECT_DOUBLE_EQ(zero.output.linear_z, 0.0);
  EXPECT_DOUBLE_EQ(zero.output.angular_x, 0.0);
  EXPECT_DOUBLE_EQ(zero.output.angular_y, 0.0);
  ASSERT_TRUE(VelocityTransformCore::plan_reference_index(4U).has_value());
  EXPECT_EQ(*VelocityTransformCore::plan_reference_index(4U), 1U);
  EXPECT_EQ(*VelocityTransformCore::plan_reference_index(1U), 0U);
  EXPECT_FALSE(VelocityTransformCore::plan_reference_index(0U).has_value());
}

TEST(VelocityTransformCore, HandlesWraparoundAndVectorNormSaturation) {
  // Given: equivalent wrapped headings and an oversized planar command.
  const auto result =
      ready_core(kPi - 0.01, -kPi + 0.01, {3.0, 4.0, 0.0, 0.0, 0.0, 9.0})
          .evaluate(SteadyTime{});

  // When/Then: trig wrap is deterministic and the vector norm is two.
  EXPECT_NEAR(std::hypot(result.output.linear_x, result.output.linear_y), 2.0,
              1e-12);
  EXPECT_NEAR(result.output.angular_z, 2.8, 1e-12);
}

TransformConfig passthrough(const double max_linear = 2.0) {
  return {"map", "base_link", max_linear, 2.8, 100ms, 100ms, 0.0, true, "",
          false};
}

TEST(VelocityTransformCore, PassthroughIgnoresPlanAndRobotYaw) {
  // Given: passthrough mode, an arbitrary robot yaw and no plan at all.
  const TwistInput command{0.3, -0.4, 9.0, 8.0, 7.0, 0.2};
  for (const double robot_yaw : {0.0, 1.0, -2.5, kPi}) {
    VelocityTransformCore core(passthrough());
    core.update_odometry("map", "base_link", yaw(robot_yaw), SteadyTime{});
    core.update_command(command, SteadyTime{});

    // When: the output is evaluated.
    const auto result = core.evaluate(SteadyTime{});

    // Then: x/y/yaw pass unrotated; the non-planar axes stay zero.
    EXPECT_EQ(result.status, fake_vel_transform::TransformStatus::ready);
    EXPECT_DOUBLE_EQ(result.output.linear_x, 0.3);
    EXPECT_DOUBLE_EQ(result.output.linear_y, -0.4);
    EXPECT_DOUBLE_EQ(result.output.angular_z, 0.2);
    EXPECT_DOUBLE_EQ(result.output.linear_z, 0.0);
  }
}

TEST(VelocityTransformCore, PassthroughKeepsLimitsAndStaleGates) {
  using fake_vel_transform::TransformStatus;
  const SteadyTime start{};
  // Given: an oversized command in passthrough mode.
  VelocityTransformCore core(passthrough(1.0));
  core.update_odometry("map", "base_link", yaw(0.7), start);
  core.update_command({3.0, 4.0, 0.0, 0.0, 0.0, 0.0}, start);

  // When/Then: the planar norm is bounded and direction is preserved.
  const auto bounded = core.evaluate(start);
  EXPECT_NEAR(std::hypot(bounded.output.linear_x, bounded.output.linear_y), 1.0,
              1e-12);
  EXPECT_NEAR(bounded.output.linear_y / bounded.output.linear_x, 4.0 / 3.0,
              1e-12);

  // When/Then: stale command and stale odometry still fail closed, and a
  // later plan message never re-enables the plan gate.
  EXPECT_EQ(core.evaluate(start + 100ms).status, TransformStatus::stale_command);
  core.update_command({0.1, 0.0, 0.0, 0.0, 0.0, 0.0}, start + 150ms);
  EXPECT_EQ(core.evaluate(start + 150ms).status,
            TransformStatus::stale_odometry);
  VelocityTransformCore no_odometry(passthrough());
  no_odometry.update_command({0.1, 0.0, 0.0, 0.0, 0.0, 0.0}, start);
  EXPECT_EQ(no_odometry.evaluate(start).status,
            TransformStatus::missing_odometry);
  no_odometry.update_odometry("map", "base_link", yaw(0.0), start);
  no_odometry.update_plan("odom", {{0.0, 0.0, 0.0, 0.0}}, start);
  EXPECT_EQ(no_odometry.evaluate(start).status, TransformStatus::ready);
}

TEST(VelocityTransformCore, AppliesForwardAndBoundedSpinPolicies) {
  // Given: forwarding disabled, static spin, and an oversized dynamic spin.
  auto core =
      ready_core(0.0, 0.0, {0.0, 0.0, 0.0, 0.0, 0.0, 2.0}, config(false, 0.5));
  core.update_spin(99.0);

  // When: the output is evaluated.
  const auto result = core.evaluate(SteadyTime{});

  // Then: input yaw is omitted and spin is bounded by the angular limit.
  EXPECT_DOUBLE_EQ(result.output.angular_z, 2.8);
}

} // namespace
