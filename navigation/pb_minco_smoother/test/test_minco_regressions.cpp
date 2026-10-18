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
#include <vector>

#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <rclcpp/rclcpp.hpp>

#include "pb_minco_smoother/costmap_esdf_adapter.hpp"
#include "pb_minco_smoother/minco_optimizer.hpp"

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
