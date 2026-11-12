// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// Pure-function tests for command_shaping.hpp (command = v0 + u0 * dt_ctrl,
// delay extrapolation, yaw unwrap) plus a closed-loop check with the real
// acados solver: under a constant-acceleration reference the per-cycle command
// change stays within a_max * dt_ctrl (the old lookahead_stage=1 state read
// gives up to 2.5x that).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "hero_mpc_controller/command_shaping.hpp"
#include "hero_mpc_controller/mpc_wrapper.hpp"

namespace {

using namespace hero_mpc_controller;  // NOLINT

TEST(CommandShaping, ControlPeriodIsClamped) {
  EXPECT_DOUBLE_EQ(clampControlPeriod(0.02), 0.02);
  EXPECT_DOUBLE_EQ(clampControlPeriod(0.001), kMinControlPeriod);
  EXPECT_DOUBLE_EQ(clampControlPeriod(0.5), kMaxControlPeriod);
  EXPECT_DOUBLE_EQ(clampControlPeriod(std::nan("")), 0.02);
  EXPECT_DOUBLE_EQ(clampControlPeriod(std::nan(""), 0.03), 0.03);
}

TEST(CommandShaping, CommandIsInitialPlusAccelTimesPeriod) {
  const auto c = commandFromControlInput({1.0, -0.5, 0.2}, 2.0, -4.0, 1.0, 0.02);
  EXPECT_DOUBLE_EQ(c.vx, 1.04);
  EXPECT_DOUBLE_EQ(c.vy, -0.58);
  EXPECT_DOUBLE_EQ(c.omega, 0.22);
}

TEST(CommandShaping, ZeroDelayLeavesPositionBitIdentical) {
  double x = 1.234567890123, y = -9.87654321;
  const double x0 = x, y0 = y;
  extrapolatePosition(x, y, {0.7, -0.3, 0.1}, 0.0);
  EXPECT_EQ(x, x0);
  EXPECT_EQ(y, y0);
  extrapolatePosition(x, y, {0.7, -0.3, 0.1}, -0.1);  // negative = disabled too
  EXPECT_EQ(x, x0);
  EXPECT_EQ(y, y0);
  // Reference sampling shift: t + 0.0 is exact.
  const double t = 3.14159;
  EXPECT_EQ(t + 0.0, t);
}

TEST(CommandShaping, DelayExtrapolatesByInitialVelocity) {
  double x = 1.0, y = 2.0;
  extrapolatePosition(x, y, {0.5, -1.0, 0.0}, 0.02);
  EXPECT_NEAR(x, 1.01, 1e-12);
  EXPECT_NEAR(y, 1.98, 1e-12);
}

TEST(CommandShaping, YawUnwrapKeepsSequenceContinuousAcrossPi) {
  const double yaw = 3.0;  // near +pi
  double prev = yaw;
  std::vector<double> out;
  // raw atan2 values going 3.0 -> 3.1 -> -3.1 (= 3.183) -> -3.0 (= 3.283)
  for (double raw : {3.0, 3.1, -3.1, -3.0}) {
    prev = unwrapNear(prev, raw);
    out.push_back(prev);
  }
  EXPECT_NEAR(out[0], 3.0, 1e-12);
  EXPECT_NEAR(out[1], 3.1, 1e-12);
  EXPECT_NEAR(out[2], 2.0 * M_PI - 3.1, 1e-12);  // -3.1 + 2pi
  EXPECT_NEAR(out[3], 2.0 * M_PI - 3.0, 1e-12);
  for (size_t i = 1; i < out.size(); ++i) {
    EXPECT_LT(std::fabs(out[i] - out[i - 1]), M_PI);
  }
  EXPECT_NEAR(unwrapNear(0.0, 2.0 * M_PI + 0.3), 0.3, 1e-12);
  EXPECT_NEAR(shortestAngularDistance(3.0, -3.0), 2.0 * M_PI - 6.0, 1e-12);
}

// ---- closed loop with the real solver --------------------------------------

struct LoopResult {
  double max_step = 0.0;  // max |v_cmd[n+1] - v_cmd[n]|
  int solved = 0;
};

LoopResult runLoop(bool from_control_input, double a_max, int stage) {
  MpcWrapper mpc;
  EXPECT_TRUE(mpc.init());
  StateWeightMatrix Q = StateWeightMatrix::Zero();
  const double q[6] = {800.0, 800.0, 20.0, 100.0, 100.0, 5.0};
  const double r[3] = {1.0, 1.0, 0.5};
  for (int i = 0; i < 6; ++i) Q(i, i) = q[i];
  InputWeightMatrix R = InputWeightMatrix::Zero();
  for (int i = 0; i < 3; ++i) R(i, i) = r[i];
  mpc.set_weights(Q, R);
  mpc.set_control_bounds(a_max, 1.0);
  mpc.set_velocity_bounds(2.0, 1.5);

  const double dt_ctrl = 0.02;
  const int N = MpcWrapper::get_horizon_steps();
  const double dt = MpcWrapper::get_timestep();
  // Reference: constant acceleration well above a_max, so the solver saturates.
  const double a_ref = 4.0 * a_max;
  double px = 0.0, vcmd = 0.0, prev_cmd = 0.0;
  LoopResult res;
  double t = 0.0;
  for (int n = 0; n < 150; ++n, t += dt_ctrl) {
    mpc.set_state(px, 0.0, 0.0, vcmd, 0.0, 0.0);
    for (int k = 0; k <= N; ++k) {
      const double tk = t + k * dt;
      const double rx = 0.5 * a_ref * tk * tk, rv = a_ref * tk;
      if (k < N) {
        RefVector y;
        y << rx, 0.0, 0.0, rv, 0.0, 0.0, a_ref, 0.0, 0.0;
        mpc.set_reference(k, y);
      } else {
        EndRefVector ye;
        ye << rx, 0.0, 0.0, rv, 0.0, 0.0;
        mpc.set_terminal_reference(ye);
      }
    }
    if (mpc.solve() != 0) continue;
    ++res.solved;
    double cmd;
    if (from_control_input) {
      cmd = vcmd + mpc.get_control(0)(kAccX) * dt_ctrl;
    } else {
      cmd = mpc.get_next_state(stage)(kVelX);
    }
    if (n > 0) res.max_step = std::max(res.max_step, std::fabs(cmd - prev_cmd));
    prev_cmd = cmd;
    vcmd = cmd;  // ideal chassis: reaches the command within the cycle
    px += vcmd * dt_ctrl;
  }
  return res;
}

TEST(CommandShapingLoop, ConstantAccelerationStepBoundedByAmaxTimesPeriod) {
  const double a_max = 2.0;
  const auto shaped = runLoop(true, a_max, 1);
  ASSERT_GT(shaped.solved, 100);
  EXPECT_LE(shaped.max_step, a_max * 0.02 + 1e-6);
  EXPECT_GT(shaped.max_step, 0.5 * a_max * 0.02);  // actually saturating

  const auto old = runLoop(false, a_max, 1);
  ASSERT_GT(old.solved, 100);
  // Old behaviour: up to a_max * 0.05 per 0.02 s cycle (documented 2.5x).
  EXPECT_GT(old.max_step, a_max * 0.02 * 1.5);
}

}  // namespace
