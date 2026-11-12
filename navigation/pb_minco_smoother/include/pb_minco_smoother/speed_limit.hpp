// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// 优化后轨迹的峰值速度检查：优化器里 max_vel 只是软惩罚项，解出的轨迹
// 峰值可能超过 max_vel。smooth() 据此决定是否降低规划速度重解（头 PVA 不变）。

#ifndef PB_MINCO_SMOOTHER__SPEED_LIMIT_HPP_
#define PB_MINCO_SMOOTHER__SPEED_LIMIT_HPP_

#include <algorithm>
#include <cmath>
#include <vector>

#include "gcopter/trajectory.hpp"

namespace pb_minco {

/// 密集采样（每段至少 20 个、间隔不超过 10 ms）得到的峰值速度模长；
/// 只统计 [0, horizon] 秒内的部分（默认全程）。
inline double densePeakSpeed(const Trajectory<5, 2> &traj,
                             double horizon = 1e18) {
    double peak = 0.0;
    double t_start = 0.0;
    for (int i = 0; i < traj.getPieceNum() && t_start < horizon; ++i) {
        const auto &piece = traj[i];
        const double dur = piece.getDuration();
        const double dur_eff = std::min(dur, horizon - t_start);
        const int n = std::max(20, static_cast<int>(std::ceil(dur_eff / 0.01)));
        for (int k = 0; k <= n; ++k) {
            peak = std::max(peak, piece.getVel(dur_eff * k / n).norm());
        }
        t_start += dur;
    }
    return peak;
}

/// 重解用的规划速度：按峰值比例降低，但不低于 min_ratio*max_vel。
inline double nextPlanSpeed(double plan_speed, double max_vel, double peak,
                            double min_ratio = 0.6) {
    return std::max(min_ratio * max_vel,
                    plan_speed * max_vel * 1.01 / peak);
}

}  // namespace pb_minco

#endif  // PB_MINCO_SMOOTHER__SPEED_LIMIT_HPP_
