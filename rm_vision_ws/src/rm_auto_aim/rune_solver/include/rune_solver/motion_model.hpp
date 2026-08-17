// EKF motion model for rune center tracking
// Adapted from FYT2024_vision rune_solver

#ifndef RUNE_SOLVER_MOTION_MODEL_HPP_
#define RUNE_SOLVER_MOTION_MODEL_HPP_

#include "rune_solver/extended_kalman_filter.hpp"
#include <ceres/ceres.h>

namespace rm_rune {

constexpr int X_N = 4, Z_N = 4;

struct Predict {
  template <typename T> void operator()(const T x0[X_N], T x1[X_N]) {
    for (int i = 0; i < X_N; ++i) {
      x1[i] = x0[i];
    }
  }
};

struct Measure {
  template <typename T> void operator()(const T x[Z_N], T z[Z_N]) {
    for (int i = 0; i < Z_N; ++i) {
      z[i] = x[i];
    }
  }
};

using RuneCenterEKF = ExtendedKalmanFilter<X_N, Z_N, Predict, Measure>;

} // namespace rm_rune
#endif
