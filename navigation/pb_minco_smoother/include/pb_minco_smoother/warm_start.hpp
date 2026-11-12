// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// 重规划热起始的速度/加速度边界条件选择（纯函数，便于单测）。

#ifndef PB_MINCO_SMOOTHER__WARM_START_HPP_
#define PB_MINCO_SMOOTHER__WARM_START_HPP_

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <vector>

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

// ---------------------------------------------------------------------------
// 头状态与路径起点的拼接。
//
// 时间一致的交接下，head_pos 可能领先机器人（= 路径起点）最多 continuity
// 阈值。若仍从 path[1] 接着走，航点序列会 head -> 退回机器人 -> 再前进，
// 轨迹起点出现回钩，梯形时间分配也把往返距离算进去。
//
// 只在路径前 search_length（累积弧长）内搜索：把 head 投影到每个线段上，取
// 距离最小的线段，返回该线段终点的下标——即 head 之后第一个应保留的路径点。
// 不搜整条路径，避免路径后段回绕到 head 附近时误拼接。
// 返回值恒在 [1, n-1]：最终目标点永不丢弃；n<=2 时返回 1（与旧行为一致）。
// ---------------------------------------------------------------------------
constexpr double kHeadSpliceSearchLength = 1.0;

inline std::size_t firstPathIndexAfterHead(
    const std::vector<Eigen::Vector2d> &pts, const Eigen::Vector2d &head,
    double search_length = kHeadSpliceSearchLength) {
    if (pts.size() <= 2) {
        return 1;
    }
    std::size_t best_index = 1;
    double best_dist = std::numeric_limits<double>::infinity();
    double arc = 0.0;
    for (std::size_t i = 0; i + 1 < pts.size() && arc < search_length; ++i) {
        const Eigen::Vector2d seg = pts[i + 1] - pts[i];
        const double len2 = seg.squaredNorm();
        double u = 0.0;
        if (len2 > 1e-12) {
            u = std::clamp((head - pts[i]).dot(seg) / len2, 0.0, 1.0);
        }
        const double dist = (head - (pts[i] + u * seg)).norm();
        if (dist < best_dist) {  // 严格小于：并列取更靠前的线段
            best_dist = dist;
            best_index = i + 1;
        }
        arc += std::sqrt(len2);
    }
    return best_index;
}

// 实测速度超过 max_vel 的该倍数即视为 LIO 尖峰，不予采用。
constexpr double kMeasuredSpeedPlausibilityFactor = 1.5;
// 实测速度模长低于该值时视为静止 (m/s)。
// 实测速度来自 map 系位置差分（见 velocityFromPositions），不是 LIO twist。
// 2026-11-11 录包 nav_185258 中，车完全静止时该信号 p99 为 0.056、最大
// 0.076 m/s，所以 0.1 已足够压住静止噪声。
constexpr double kMeasuredVelocityDeadband = 0.1;

// 过死区 + 可信度检查后的实测速度。
struct MeasuredVelocity {
    Eigen::Vector2d velocity;  // 死区后；不可信时为零
    bool rejected;             // 非有限或远超 max_vel（LIO 尖峰）
};

inline MeasuredVelocity sanitizeMeasuredVelocity(
    const Eigen::Vector2d &raw, double max_vel,
    double deadband = kMeasuredVelocityDeadband) {
    if (!raw.allFinite() ||
        raw.norm() > kMeasuredSpeedPlausibilityFactor * max_vel) {
        return {Eigen::Vector2d::Zero(), true};
    }
    if (raw.norm() < deadband) {
        return {Eigen::Vector2d::Zero(), false};
    }
    return {raw, false};
}

enum class HandoffReason {
    // 机器人在参考点附近：头状态 = 上一条轨迹在 t_solve 的 PVA。
    kTrackingReference,
    // 机器人离参考点太远（被堵/被推/重定位跳变）：头状态 = 机器人实测状态。
    kResetFarFromReference,
    // 参考 PVA 非有限：同上处理。
    kResetInvalidReference,
};

struct Handoff {
    Eigen::Vector2d position;
    Eigen::Vector2d velocity;
    Eigen::Vector2d acceleration;
    HandoffReason reason;
    double error;             // |robot - reference| (m)，参考无效时为 inf
    bool measured_rejected;   // 重置分支中实测速度被判为不可信
};

// 时间一致的重规划交接（Fast-Planner / EGO-Planner 做法）。
//
// 新轨迹的头状态取上一条轨迹在 t_solve（本次求解开始时刻）的 PVA，而不是
// 机器人在旧轨迹上的"投影"，新轨迹也以 t_solve 为起始时间戳发布。这样任意
// 时刻新旧参考相同，MPC（按时间索引采样）自动跳过求解期间已过去的部分。
//
// 旧的投影方案有自维持的零速环：车比计划慢 -> 实测速度低于死区被置零 ->
// 新轨迹从 v=0 起步 -> 车几乎不动 -> 下一次投影落在 tau≈0 处仍是 v=0。
// 现在跟踪误差由 MPC 闭环消除，参考速度不再被实测速度拉低。
//
// 机器人与参考相距超过 tracking_threshold 时才重置为机器人实测状态
// （位置 = 机器人位置，速度 = 实测速度，加速度 = 0）。
inline Handoff selectHandoff(const Eigen::Vector2d &reference_pos,
                             const Eigen::Vector2d &reference_vel,
                             const Eigen::Vector2d &reference_acc,
                             const Eigen::Vector2d &robot_pos,
                             const Eigen::Vector2d &raw_measured_velocity,
                             double tracking_threshold, double max_vel,
                             double max_acc,
                             double measured_deadband = kMeasuredVelocityDeadband) {
    const bool reference_finite = reference_pos.allFinite() &&
                                  reference_vel.allFinite() &&
                                  reference_acc.allFinite();
    const double error = reference_finite
                             ? (robot_pos - reference_pos).norm()
                             : std::numeric_limits<double>::infinity();

    if (reference_finite && error <= tracking_threshold) {
        Eigen::Vector2d vel = reference_vel;
        if (vel.norm() > max_vel) {
            vel *= max_vel / vel.norm();
        }
        Eigen::Vector2d acc = reference_acc;
        if (acc.norm() > max_acc) {
            acc *= max_acc / acc.norm();
        }
        return {reference_pos, vel, acc, HandoffReason::kTrackingReference,
                error, false};
    }

    const MeasuredVelocity measured =
        sanitizeMeasuredVelocity(raw_measured_velocity, max_vel, measured_deadband);
    return {robot_pos,
            measured.velocity,
            Eigen::Vector2d::Zero(),
            reference_finite ? HandoffReason::kResetFarFromReference
                             : HandoffReason::kResetInvalidReference,
            error,
            measured.rejected};
}

}  // namespace pb_minco

#endif  // PB_MINCO_SMOOTHER__WARM_START_HPP_
