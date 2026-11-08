// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// MPC 初始速度选择（纯函数，便于单测）。
//
// 背景：LIO 里程计速度在车完全静止时也有 ~0.05 m/s 标准差、峰值 ~0.2 m/s
// 的噪声，车运动/抖动时还会出现 0.5~1.2 m/s 的尖峰（2026-11-07 实车录包和
// 日志）。MPC 以它为初始状态、输出约 0.05 s 后的预测速度，指令≈测量值±0.1
// m/s，形成"速度噪声 → 指令 → 舵轮抖 → 噪声"的正反馈。
//
// 这里和上游 HERO_2026_Sentry_NAV 的做法一致：以上一周期自己发出的指令为
// 初始速度（底盘是速度伺服，指令即期望状态），指令一轮轮积累推动底盘，不被
// 噪声打断（上游称"蓄力"，防止死锁）。只在以下情况使用测量值：
//   * 没有上一条指令（启动、刚激活）；
//   * 上一条指令已过期（控制中断过，例如目标之间，避免继承失效的速度）；
//   * （可选，默认关闭）测量值与指令大幅偏离。
// 用到测量值时都先过死区和合理性检查，噪声和尖峰按静止处理。

#ifndef HERO_MPC_CONTROLLER__INITIAL_VELOCITY_HPP_
#define HERO_MPC_CONTROLLER__INITIAL_VELOCITY_HPP_

#include <cmath>
#include <limits>

namespace hero_mpc_controller {

struct PlanarVelocity {
  double vx;     // 世界系 x [m/s]
  double vy;     // 世界系 y [m/s]
  double omega;  // [rad/s]
};

enum class InitialVelocitySource {
  previous_command,  // 沿用上一周期指令（正常情况）
  measured_no_history,
  measured_stale,
  measured_diverged,
};

struct InitialVelocity {
  PlanarVelocity velocity;
  InitialVelocitySource source;
};

// 上一条指令超过该时长未更新即视为中断，重新从测量值起步 [s]。
constexpr double kCommandHistoryTimeout = 0.2;

// 测量线速度模长低于该值按静止处理 [m/s]（静止时 LIO 速度噪声峰值 ~0.2）。
constexpr double kMeasuredVelocityDeadband = 0.2;

// 测量值与上一条指令的线速度偏差超过该值才回到测量值 [m/s]；<= 0 表示关闭。
//
// 默认关闭（和上游一致）。实车上这个回退几乎一直触发：底盘跟不上指令（起步
// 静摩擦、下位机限幅）时偏差长期存在；LIO 速度尖峰（0.5~1.2 m/s，车几乎没动）
// 也会触发，两种情况都会把积累的指令复位到噪声上。
constexpr double kMeasuredDivergenceThreshold = 0.0;

// 测量值过死区和合理性检查：线速度模长小于 deadband 或大于
// max_plausible_speed（视为 LIO 尖峰）都按静止处理；非有限值也按静止处理。
// 角速度不受影响（MPC 的 ω 状态不与平移耦合）。
inline PlanarVelocity sanitizeMeasuredVelocity(
    const PlanarVelocity &measured, double deadband,
    double max_plausible_speed) {
  if (!std::isfinite(measured.vx) || !std::isfinite(measured.vy)) {
    return {0.0, 0.0, std::isfinite(measured.omega) ? measured.omega : 0.0};
  }
  const double speed = std::hypot(measured.vx, measured.vy);
  if (speed < deadband || speed > max_plausible_speed) {
    return {0.0, 0.0, std::isfinite(measured.omega) ? measured.omega : 0.0};
  }
  return measured;
}

inline InitialVelocity selectInitialVelocity(
    const PlanarVelocity &raw_measured, bool has_previous,
    const PlanarVelocity &previous, double previous_age_seconds,
    double divergence_threshold = kMeasuredDivergenceThreshold,
    double measured_deadband = kMeasuredVelocityDeadband,
    double max_plausible_speed = std::numeric_limits<double>::infinity()) {
  const PlanarVelocity measured =
      sanitizeMeasuredVelocity(raw_measured, measured_deadband,
                               max_plausible_speed);
  if (!has_previous || !std::isfinite(previous.vx) ||
      !std::isfinite(previous.vy) || !std::isfinite(previous.omega)) {
    return {measured, InitialVelocitySource::measured_no_history};
  }
  if (!(previous_age_seconds >= 0.0) ||
      previous_age_seconds > kCommandHistoryTimeout) {
    return {measured, InitialVelocitySource::measured_stale};
  }
  if (divergence_threshold > 0.0 && std::isfinite(raw_measured.vx) &&
      std::isfinite(raw_measured.vy)) {
    const double divergence =
        std::hypot(measured.vx - previous.vx, measured.vy - previous.vy);
    if (divergence > divergence_threshold) {
      return {measured, InitialVelocitySource::measured_diverged};
    }
  }
  return {previous, InitialVelocitySource::previous_command};
}

}  // namespace hero_mpc_controller

#endif  // HERO_MPC_CONTROLLER__INITIAL_VELOCITY_HPP_
