// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// 重规划热起始的速度/加速度边界条件选择（纯函数，便于单测）。

#ifndef PB_MINCO_SMOOTHER__WARM_START_HPP_
#define PB_MINCO_SMOOTHER__WARM_START_HPP_

#include <Eigen/Core>

namespace pb_minco {

struct WarmStart {
    Eigen::Vector2d velocity;
    Eigen::Vector2d acceleration;
    // 采用了里程计实测速度（投影被判失效）
    bool used_measured;
    // 实测速度不可信（非有限或远超 max_vel，例如 LIO 过坡边沿的尖峰）
    bool measured_rejected;
};

// 投影与实测相差超过该值即认为投影已失效 (m/s)。
constexpr double kProjectionVelocityMismatch = 0.3;
// 实测速度超过 max_vel 的该倍数即视为 LIO 尖峰，不予采用。
constexpr double kMeasuredSpeedPlausibilityFactor = 1.5;

// 投影与实测一致时沿用投影的完整速度/加速度，保证重规划前后连续；
// 投影失效（如目标完成后已停稳）时改用实测速度并从零加速度起步。
// 实测速度本身不可信时保留投影：LIO 速度尖峰（实测 2.8 m/s，真值
// 0.4 m/s）若被采用，会生成参考速度数倍于 max_vel 的轨迹。
inline WarmStart selectWarmStart(const Eigen::Vector2d &projected_velocity,
                                 const Eigen::Vector2d &projected_acceleration,
                                 const Eigen::Vector2d &measured_velocity,
                                 double max_vel, double max_acc) {
    const bool projection_finite =
        projected_velocity.allFinite() && projected_acceleration.allFinite();
    const bool measured_plausible =
        measured_velocity.allFinite() &&
        measured_velocity.norm() <= kMeasuredSpeedPlausibilityFactor * max_vel;

    if (!projection_finite) {
        return {measured_plausible ? measured_velocity : Eigen::Vector2d::Zero(),
                Eigen::Vector2d::Zero(), measured_plausible, !measured_plausible};
    }

    Eigen::Vector2d acceleration = projected_acceleration;
    if (acceleration.norm() > max_acc) {
        acceleration *= max_acc / acceleration.norm();
    }
    if (!measured_plausible) {
        return {projected_velocity, acceleration, false, true};
    }
    if ((measured_velocity - projected_velocity).norm() >
        kProjectionVelocityMismatch) {
        return {measured_velocity, Eigen::Vector2d::Zero(), true, false};
    }
    return {projected_velocity, acceleration, false, false};
}

}  // namespace pb_minco

#endif  // PB_MINCO_SMOOTHER__WARM_START_HPP_
