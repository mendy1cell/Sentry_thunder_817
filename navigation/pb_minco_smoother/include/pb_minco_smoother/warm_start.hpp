// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// 重规划热起始的速度/加速度边界条件选择（纯函数，便于单测）。

#ifndef PB_MINCO_SMOOTHER__WARM_START_HPP_
#define PB_MINCO_SMOOTHER__WARM_START_HPP_

#include <Eigen/Core>
#include <deque>

namespace pb_minco {

// ---------------------------------------------------------------------------
// 由位置差分得到的机器人速度（取代 LIO 里程计 twist）。
//
// LIO 的 twist 速度噪声很大：车完全静止时标准差 ~0.05 m/s、峰值 ~0.2 m/s，
// 车运动/抖动时还会出现 0.5~1.2 m/s 的尖峰。而 LIO 位置很稳（静止时抖动
// ~2 cm），0.5 s 窗口的位置差分速度静止时中位数 ~0.02、p90 ~0.04 m/s。
// ---------------------------------------------------------------------------
struct PositionSample {
    double time;  // s
    double x;     // m, map 系
    double y;
};

// 差分窗口：取窗口内最老的样本。窗口内跨度不足 kVelocityMinSpan 时视为信息
// 不足，返回零（刚启动、里程计刚恢复）。
constexpr double kVelocityWindow = 0.5;
constexpr double kVelocityMinSpan = 0.3;

// history 按时间升序排列，最后一个元素是最新样本。
inline Eigen::Vector2d velocityFromPositions(
    const std::deque<PositionSample> &history) {
    if (history.size() < 2) {
        return Eigen::Vector2d::Zero();
    }
    const PositionSample &newest = history.back();
    for (const PositionSample &sample : history) {
        const double age = newest.time - sample.time;
        if (age > kVelocityWindow) {
            continue;
        }
        if (age < kVelocityMinSpan) {
            return Eigen::Vector2d::Zero();
        }
        return Eigen::Vector2d((newest.x - sample.x) / age,
                               (newest.y - sample.y) / age);
    }
    return Eigen::Vector2d::Zero();
}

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
// 实测速度模长低于该值时视为静止 (m/s)。
// LIO 速度在车完全静止时也有 ~0.05 m/s 标准差、峰值 ~0.2 m/s 的噪声
// （2026-11-07 静止录包，云台不转）。若把这个噪声当作起点速度，每次重规划
// 的轨迹开头都会带一个方向随机的"钩子"（t=0 时的行进方向散布在 ±180°，
// 0.5~1 s 后才收敛到目标方向）。
constexpr double kMeasuredVelocityDeadband = 0.2;

// 投影与实测一致时沿用投影的完整速度/加速度，保证重规划前后连续；
// 投影失效（如目标完成后已停稳）时改用实测速度并从零加速度起步。
// 实测速度本身不可信时保留投影：LIO 速度尖峰（实测 2.8 m/s，真值
// 0.4 m/s）若被采用，会生成参考速度数倍于 max_vel 的轨迹。
//
// 实测速度先过死区：模长小于 measured_deadband 的按静止（零向量）处理，
// 之后的一致性比较、可信度判断和输出都用死区后的值。投影值不受影响。
inline WarmStart selectWarmStart(
    const Eigen::Vector2d &projected_velocity,
    const Eigen::Vector2d &projected_acceleration,
    const Eigen::Vector2d &raw_measured_velocity, double max_vel,
    double max_acc, double measured_deadband = kMeasuredVelocityDeadband) {
    const bool projection_finite =
        projected_velocity.allFinite() && projected_acceleration.allFinite();
    const Eigen::Vector2d measured_velocity =
        (raw_measured_velocity.allFinite() &&
         raw_measured_velocity.norm() < measured_deadband)
            ? Eigen::Vector2d::Zero().eval()
            : raw_measured_velocity;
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
