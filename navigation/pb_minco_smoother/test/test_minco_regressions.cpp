// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// 局部路径抖动回归：
//   1. 未知代价 (255) 不能被 ESDF 当成障碍——否则机器人"深陷障碍内部"，
//      优化器把轨迹时间压到极短，参考速度达 10+ m/s。
//   2. extractSolution 必须与代价计算使用同一 τ→T 映射 (forwardT)。

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <vector>

#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <rclcpp/rclcpp.hpp>

#include "pb_minco_smoother/costmap_esdf_adapter.hpp"
#include "pb_minco_smoother/minco_optimizer.hpp"
#include "pb_minco_smoother/warm_start.hpp"

namespace {

using pb_minco::CostmapESDFAdapter;
using pb_minco::MincoOptimizer;
using pb_minco::MincoOptimizerConfig;

// 0.05 m 分辨率、8x8 m，全部未知；x = 1.8 m 处一条致命障碍竖线。
nav2_costmap_2d::Costmap2D makeUnknownCostmap() {
    nav2_costmap_2d::Costmap2D costmap(160, 160, 0.05, -4.0, -4.0,
                                       nav2_costmap_2d::NO_INFORMATION);
    unsigned int mx = 0;
    unsigned int my = 0;
    costmap.worldToMap(1.8, 0.0, mx, my);
    // 三格厚，避免查询点落在格子边界时取到相邻自由格
    for (unsigned int y = 0; y < costmap.getSizeInCellsY(); ++y) {
        for (unsigned int x = mx - 1; x <= mx + 1; ++x) {
            costmap.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
        }
    }
    return costmap;
}

MincoOptimizerConfig simConfig() {
    // 与 nav2_params_sim.yaml 第二阶段参数一致
    MincoOptimizerConfig c;
    c.weight_smooth = 1.0;
    c.weight_obstacle = 7500.0;
    c.weight_feasibility = 100.0;
    c.weight_time = 25.0;
    c.weight_mean_time = 100.0;
    c.max_vel = 0.6;
    c.max_acc = 0.8;
    c.safe_distance = 0.3;
    c.max_iterations = 8000;
    c.g_epsilon = 0.0;
    c.integral_resolution = 32;
    return c;
}

}  // namespace

TEST(CostmapEsdfAdapter, UnknownCellsAreFreeSpace) {
    auto costmap = makeUnknownCostmap();
    CostmapESDFAdapter adapter(rclcpp::get_logger("test"), 3.0, 1.0);
    const std::vector<Eigen::Vector2d> path{{-1.0, 0.0}, {1.0, 0.0}};
    ASSERT_TRUE(adapter.updateSnapshot(&costmap, path));

    // 未知区内、距障碍 1.8 m 的点必须是正距离（自由空间）
    EXPECT_GT(adapter.getDistance(0.0, 0.0), 1.5);
    // 致命障碍本身仍是障碍
    EXPECT_LE(adapter.getDistance(1.8, 0.0), 0.0);
}

TEST(MincoOptimizer, ReportedTimesMatchOptimizedTrajectory) {
    // 4.9 m 直线，按梯形速度分配的总时间均分为约 0.22 s 的短段。
    // exp 与 forwardT 只在 T≈1 s 附近接近，短段才能暴露映射不一致：
    // exp(backwardT(0.22)) ≈ 0.16 s，轨迹会被压缩约 30%。
    const double length = 4.9;
    const int pieces = 40;
    const double init_total = 8.92;

    Eigen::Matrix<double, 2, 3> head = Eigen::Matrix<double, 2, 3>::Zero();
    Eigen::Matrix<double, 2, 3> tail = Eigen::Matrix<double, 2, 3>::Zero();
    tail.col(0) << length, 0.0;
    Eigen::Matrix2Xd inner(2, pieces - 1);
    for (int i = 0; i < pieces - 1; ++i) {
        inner.col(i) << length * (i + 1) / pieces, 0.0;
    }
    const Eigen::VectorXd times =
        Eigen::VectorXd::Constant(pieces, init_total / pieces);

    MincoOptimizer optimizer;
    optimizer.setConfig(simConfig());
    optimizer.initialize(head, tail, pieces);
    ASSERT_TRUE(optimizer.optimize(inner, times));

    Trajectory<5, 2> traj;
    optimizer.getTrajectory(traj);
    ASSERT_EQ(traj.getPieceNum(), pieces);

    // 输出轨迹的分段时间必须就是优化结果
    const Eigen::VectorXd &opt_times = optimizer.getOptimizedTimes();
    EXPECT_NEAR(traj.getTotalDuration(), opt_times.sum(), 1e-9);
    EXPECT_GE(opt_times.minCoeff(), simConfig().min_time * 0.99);

    // 时间未被压缩：以 max_vel 匀速走完 4.9 m 也至少需要 length / max_vel
    EXPECT_GT(traj.getTotalDuration(), length / simConfig().max_vel);
}

// 热起始：LIO 过坡边沿的速度尖峰（实测 2.8 m/s，真值 0.4 m/s）不能被
// 当作起点速度，否则新轨迹参考速度数倍于 max_vel。
TEST(WarmStart, RejectsImplausibleMeasuredSpeedAndKeepsProjection) {
    const Eigen::Vector2d projected(0.4, 0.1);
    const Eigen::Vector2d projected_acc(0.2, 0.0);
    const pb_minco::WarmStart warm = pb_minco::selectWarmStart(
        projected, projected_acc, Eigen::Vector2d(2.8, 0.2), 0.6, 0.8);
    EXPECT_TRUE(warm.measured_rejected);
    EXPECT_FALSE(warm.used_measured);
    EXPECT_TRUE(warm.velocity.isApprox(projected));
    EXPECT_TRUE(warm.acceleration.isApprox(projected_acc));

    const pb_minco::WarmStart nan_measured = pb_minco::selectWarmStart(
        projected, projected_acc,
        Eigen::Vector2d(std::numeric_limits<double>::quiet_NaN(), 0.0), 0.6,
        0.8);
    EXPECT_TRUE(nan_measured.measured_rejected);
    EXPECT_TRUE(nan_measured.velocity.isApprox(projected));
}

TEST(PositionVelocity, ParkedRobotWithPositionJitterReadsNearZero) {
    // 静止录包水平：位置抖动 ±1 cm，37 Hz。差分速度必须远小于 0.2 m/s 死区。
    std::deque<pb_minco::PositionSample> history;
    unsigned int seed = 12345U;
    auto jitter = [&seed]() {
        seed = seed * 1664525U + 1013904223U;
        return (static_cast<double>(seed >> 8) / 16777216.0 - 0.5) * 0.02;
    };
    double worst = 0.0;
    for (int i = 0; i < 400; ++i) {
        const double t = i / 37.0;
        history.push_back({t, jitter(), jitter()});
        while (!history.empty() && t - history.front().time > 0.6) {
            history.pop_front();
        }
        worst = std::max(worst,
                         pb_minco::velocityFromPositions(history).norm());
    }
    EXPECT_LT(worst, 0.1);
}

TEST(PositionVelocity, ConstantMotionIsRecovered) {
    std::deque<pb_minco::PositionSample> history;
    for (int i = 0; i < 30; ++i) {
        const double t = i / 37.0;
        history.push_back({t, 0.3 * t, -0.1 * t});
    }
    const Eigen::Vector2d v = pb_minco::velocityFromPositions(history);
    EXPECT_NEAR(v.x(), 0.3, 1e-9);
    EXPECT_NEAR(v.y(), -0.1, 1e-9);
}

TEST(PositionVelocity, TooLittleHistoryMeansNoVelocity) {
    std::deque<pb_minco::PositionSample> history;
    EXPECT_TRUE(pb_minco::velocityFromPositions(history).isZero());
    history.push_back({0.0, 0.0, 0.0});
    EXPECT_TRUE(pb_minco::velocityFromPositions(history).isZero());
    history.push_back({0.1, 0.5, 0.0});  // only 0.1 s span: not enough
    EXPECT_TRUE(pb_minco::velocityFromPositions(history).isZero());
}

TEST(WarmStart, StaleProjectionFallsBackToPlausibleMeasurement) {
    // 投影报 0.9 m/s，实测 0.4 m/s（超过死区，是真实的运动）：采用实测。
    const pb_minco::WarmStart warm = pb_minco::selectWarmStart(
        Eigen::Vector2d(0.9, 0.0), Eigen::Vector2d(0.5, 0.0),
        Eigen::Vector2d(0.4, 0.0), 0.6, 0.8);
    EXPECT_TRUE(warm.used_measured);
    EXPECT_FALSE(warm.measured_rejected);
    EXPECT_TRUE(warm.velocity.isApprox(Eigen::Vector2d(0.4, 0.0)));
    EXPECT_TRUE(warm.acceleration.isZero());
}

TEST(WarmStart, StoppedRobotStartsFromRestInsteadOfNoise) {
    // 目标完成后已停稳：投影仍报 0.6 m/s，实测只剩 LIO 静止噪声
    // （0.02~0.19 m/s，方向随意）。起点速度必须是零，而不是噪声。
    for (const Eigen::Vector2d &noise :
         {Eigen::Vector2d(0.02, 0.0), Eigen::Vector2d(-0.1, 0.08),
          Eigen::Vector2d(0.0, -0.19), Eigen::Vector2d(-0.13, -0.13)}) {
        const pb_minco::WarmStart warm = pb_minco::selectWarmStart(
            Eigen::Vector2d(0.6, 0.0), Eigen::Vector2d(0.5, 0.0), noise, 0.6,
            0.8);
        EXPECT_TRUE(warm.used_measured);
        EXPECT_TRUE(warm.velocity.isZero());
        EXPECT_TRUE(warm.acceleration.isZero());
    }
}

TEST(WarmStart, DeadbandBoundaryAndCustomValue) {
    const Eigen::Vector2d projected(0.9, 0.0);
    const Eigen::Vector2d acc(0.0, 0.0);
    // 刚好在死区外：保留实测。
    const pb_minco::WarmStart outside = pb_minco::selectWarmStart(
        projected, acc, Eigen::Vector2d(0.0, 0.21), 0.6, 0.8);
    EXPECT_TRUE(outside.velocity.isApprox(Eigen::Vector2d(0.0, 0.21)));
    // 调大死区后同一个值被吃掉。
    const pb_minco::WarmStart widened = pb_minco::selectWarmStart(
        projected, acc, Eigen::Vector2d(0.0, 0.21), 0.6, 0.8, 0.3);
    EXPECT_TRUE(widened.velocity.isZero());
    // 死区为 0 即关闭：与旧行为一致。
    const pb_minco::WarmStart off = pb_minco::selectWarmStart(
        projected, acc, Eigen::Vector2d(0.02, 0.0), 0.6, 0.8, 0.0);
    EXPECT_TRUE(off.velocity.isApprox(Eigen::Vector2d(0.02, 0.0)));
}

TEST(WarmStart, DeadbandDoesNotHideAProjectionTheRobotIsActuallyFollowing) {
    // 投影 0.15 m/s，实测噪声 0.1 m/s：死区后实测为 0，与投影只差 0.15
    // （< 0.3 的失效阈值），仍沿用投影的完整速度/加速度。
    const pb_minco::WarmStart warm = pb_minco::selectWarmStart(
        Eigen::Vector2d(0.15, 0.0), Eigen::Vector2d(0.4, 0.0),
        Eigen::Vector2d(-0.05, 0.09), 0.6, 0.8);
    EXPECT_FALSE(warm.used_measured);
    EXPECT_TRUE(warm.velocity.isApprox(Eigen::Vector2d(0.15, 0.0)));
    EXPECT_TRUE(warm.acceleration.isApprox(Eigen::Vector2d(0.4, 0.0)));
}

TEST(WarmStart, AgreeingProjectionKeepsContinuityWithBoundedAcceleration) {
    const pb_minco::WarmStart warm = pb_minco::selectWarmStart(
        Eigen::Vector2d(0.3, 0.0), Eigen::Vector2d(3.0, 4.0),
        Eigen::Vector2d(0.35, 0.05), 0.6, 0.8);
    EXPECT_FALSE(warm.used_measured);
    EXPECT_TRUE(warm.velocity.isApprox(Eigen::Vector2d(0.3, 0.0)));
    EXPECT_NEAR(warm.acceleration.norm(), 0.8, 1e-12);

    // 投影非有限、实测也是尖峰：从静止起步。
    const pb_minco::WarmStart broken = pb_minco::selectWarmStart(
        Eigen::Vector2d(std::numeric_limits<double>::infinity(), 0.0),
        Eigen::Vector2d::Zero(), Eigen::Vector2d(5.0, 0.0), 0.6, 0.8);
    EXPECT_TRUE(broken.velocity.isZero());
    EXPECT_TRUE(broken.acceleration.isZero());
}
