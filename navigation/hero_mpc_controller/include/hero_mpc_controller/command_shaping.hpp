// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// MPC 指令整形与延迟补偿的纯函数（无 ROS / acados 依赖，便于单测）。
//
// 1. 指令整形：旧做法发出第 lookahead_stage 步（dt = 0.05 s）的预测速度，而
//    控制周期只有 0.02 s，且上一指令又被当作下一周期的初始速度，于是每个
//    周期指令最多变化 a_max * 0.05（= 2.5 倍加速度上限，实测 p99 6.8 m/s²）。
//    新做法：指令 = 初始速度 + 第 0 步控制量(加速度) * 实际控制周期，
//    每周期变化不超过 a_max * dt_ctrl。
// 2. 延迟补偿：底盘响应滞后 delay_time，初始位置按上一周期指令外推。
// 3. 航向参考展开：参考 yaw 序列相对当前 yaw 做 ±π 展开，避免跨 ±π 转整圈。

#ifndef HERO_MPC_CONTROLLER__COMMAND_SHAPING_HPP_
#define HERO_MPC_CONTROLLER__COMMAND_SHAPING_HPP_

#include <algorithm>
#include <cmath>

#include "hero_mpc_controller/initial_velocity.hpp"

namespace hero_mpc_controller {

/// 控制周期的合法范围 [s]
constexpr double kMinControlPeriod = 0.01;
constexpr double kMaxControlPeriod = 0.05;

/// 把控制周期限制在 [kMinControlPeriod, kMaxControlPeriod]；非有限值取上限内的
/// fallback（同样被限幅）。
inline double clampControlPeriod(double dt, double fallback = 0.02) {
  if (!std::isfinite(dt)) {
    dt = fallback;
  }
  return std::clamp(dt, kMinControlPeriod, kMaxControlPeriod);
}

/// 指令 = 初始速度 + 第 0 步控制量 * 控制周期（世界系）。
inline PlanarVelocity commandFromControlInput(const PlanarVelocity &initial,
                                              double ax, double ay,
                                              double alpha, double dt_ctrl) {
  return {initial.vx + ax * dt_ctrl, initial.vy + ay * dt_ctrl,
          initial.omega + alpha * dt_ctrl};
}

/// 按上一周期指令把位置外推 delay_time；delay_time <= 0（或非有限）时原样返回，
/// 与旧行为逐位一致。
inline void extrapolatePosition(double &x, double &y,
                                const PlanarVelocity &velocity,
                                double delay_time) {
  if (!(delay_time > 0.0)) {
    return;
  }
  x += velocity.vx * delay_time;
  y += velocity.vy * delay_time;
}

/// 角度差归一到 [-π, π]（等价 angles::shortest_angular_distance(from, to)）。
inline double shortestAngularDistance(double from, double to) {
  double d = std::fmod(to - from, 2.0 * M_PI);
  if (d > M_PI) {
    d -= 2.0 * M_PI;
  } else if (d < -M_PI) {
    d += 2.0 * M_PI;
  }
  return d;
}

/// 返回与 `previous` 相差不超过 π 的、等价于 `raw` 的角度（累加展开一步）。
inline double unwrapNear(double previous, double raw) {
  return previous + shortestAngularDistance(previous, raw);
}

}  // namespace hero_mpc_controller

#endif  // HERO_MPC_CONTROLLER__COMMAND_SHAPING_HPP_
