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

namespace {
using V2 = Eigen::Vector2d;
constexpr double kThr = 0.4;
constexpr double kMaxVel = 2.0;
constexpr double kMaxAcc = 3.0;

pb_minco::Handoff handoff(const V2 &ref_p, const V2 &ref_v, const V2 &ref_a,
                          const V2 &robot, const V2 &measured) {
    return pb_minco::selectHandoff(ref_p, ref_v, ref_a, robot, measured, kThr,
                                   kMaxVel, kMaxAcc);
}
}  // namespace

// 零速环回归：车比计划慢（实测低于死区或很低），头状态必须仍是参考 PVA。
TEST(Handoff, SlowRobotWithinThresholdKeepsReferenceVelocity) {
    const V2 ref_p(1.0, 0.0), ref_v(0.5, 0.0), ref_a(0.3, 0.0);
    for (double m : {0.0, 0.02, 0.07, 0.1, 0.14}) {
        const auto h = handoff(ref_p, ref_v, ref_a, V2(0.95, 0.0), V2(m, 0.0));
        EXPECT_EQ(h.reason, pb_minco::HandoffReason::kTrackingReference);
        EXPECT_TRUE(h.velocity.isApprox(ref_v)) << m;
        EXPECT_TRUE(h.acceleration.isApprox(ref_a)) << m;
        EXPECT_TRUE(h.position.isApprox(ref_p)) << m;
    }
}

// 链式回归：机器人完全不动，参考以 0.5 m/s 远离。阈值内速度不得塌缩为 0，
// 超出后重置为机器人位置 + 实测（零）速度。
TEST(Handoff, StationaryRobotChainDoesNotCollapseUntilThreshold) {
    const double dt = 0.22, v = 0.5;
    const V2 robot(0.0, 0.0);
    int resets = 0;
    for (int k = 0; k < 10; ++k) {
        const V2 ref_p(v * dt * k, 0.0);
        const auto h = handoff(ref_p, V2(v, 0.0), V2::Zero(), robot, V2::Zero());
        if (ref_p.norm() <= kThr) {
            EXPECT_EQ(h.reason, pb_minco::HandoffReason::kTrackingReference) << k;
            EXPECT_DOUBLE_EQ(h.velocity.x(), v) << k;
        } else {
            ++resets;
            EXPECT_EQ(h.reason, pb_minco::HandoffReason::kResetFarFromReference)
                << k;
            EXPECT_TRUE(h.position.isApprox(robot));
            EXPECT_TRUE(h.velocity.isZero());
            EXPECT_TRUE(h.acceleration.isZero());
        }
    }
    EXPECT_EQ(resets, 6);  // k = 4..9
}

TEST(Handoff, FarFromReferenceUsesRobotStateAndMeasuredVelocity) {
    const auto h = handoff(V2(3.0, 0.0), V2(1.0, 0.0), V2(1.0, 0.0),
                           V2(2.0, 0.5), V2(0.3, -0.2));
    EXPECT_EQ(h.reason, pb_minco::HandoffReason::kResetFarFromReference);
    EXPECT_TRUE(h.position.isApprox(V2(2.0, 0.5)));
    EXPECT_TRUE(h.velocity.isApprox(V2(0.3, -0.2)));
    EXPECT_TRUE(h.acceleration.isZero());
    EXPECT_FALSE(h.measured_rejected);
    EXPECT_NEAR(h.error, V2(1.0, -0.5).norm(), 1e-12);
}

TEST(Handoff, ImplausibleMeasuredSpikeGivesZeroVelocity) {
    const auto spike = handoff(V2(3.0, 0.0), V2(1.0, 0.0), V2::Zero(),
                               V2(0.0, 0.0), V2(5.0, 0.0));
    EXPECT_TRUE(spike.velocity.isZero());
    EXPECT_TRUE(spike.measured_rejected);
    const auto nan = handoff(
        V2(3.0, 0.0), V2(1.0, 0.0), V2::Zero(), V2(0.0, 0.0),
        V2(std::numeric_limits<double>::quiet_NaN(), 0.0));
    EXPECT_TRUE(nan.velocity.isZero());
    EXPECT_TRUE(nan.measured_rejected);
}

TEST(Handoff, ParkedNoiseInResetBranchIsZeroed) {
    for (double m : {0.03, 0.056, 0.076, 0.099}) {
        const auto h = handoff(V2(3.0, 0.0), V2(1.0, 0.0), V2::Zero(),
                               V2(0.0, 0.0), V2(0.0, m));
        EXPECT_TRUE(h.velocity.isZero()) << m;
    }
    // 死区之上保留
    const auto moving = handoff(V2(3.0, 0.0), V2(1.0, 0.0), V2::Zero(),
                                V2(0.0, 0.0), V2(0.0, 0.12));
    EXPECT_NEAR(moving.velocity.y(), 0.12, 1e-12);
}

TEST(Handoff, TrackingBranchClampsVelocityAndAcceleration) {
    const auto h = handoff(V2(0, 0), V2(5.0, 0.0), V2(0.0, 9.0), V2(0, 0),
                           V2::Zero());
    EXPECT_NEAR(h.velocity.norm(), kMaxVel, 1e-12);
    EXPECT_NEAR(h.acceleration.norm(), kMaxAcc, 1e-12);
}

TEST(Handoff, NonFiniteReferenceResetsToRobot) {
    const auto h = handoff(V2(std::numeric_limits<double>::infinity(), 0.0),
                           V2::Zero(), V2::Zero(), V2(1, 1), V2(0.4, 0.0));
    EXPECT_EQ(h.reason, pb_minco::HandoffReason::kResetInvalidReference);
    EXPECT_TRUE(h.position.isApprox(V2(1, 1)));
    EXPECT_TRUE(h.velocity.isApprox(V2(0.4, 0.0)));
}

// 求值时刻超过轨迹末端时，tau 被钳到 duration，参考即末端状态。
TEST(Handoff, ReferencePastTrajectoryEndClampsToEndState) {
    // 单段五次多项式，x: 0 -> 2 m，T = 1 s，起止速度/加速度为 0：
    // s(t) = 2 (10 t^3 - 15 t^4 + 6 t^5)；系数列按高次在前 (t^5 ... t^0)。
    const double duration = 1.0;
    Piece<5, 2>::CoefficientMat c;
    c.setZero();
    c(0, 0) = 12.0;
    c(0, 1) = -30.0;
    c(0, 2) = 20.0;
    Trajectory<5, 2> traj(std::vector<double>{duration},
                          std::vector<Piece<5, 2>::CoefficientMat>{c});
    ASSERT_NEAR(traj.getTotalDuration(), duration, 1e-12);

    const double query_age = 5.0;
    const double tau = std::clamp(query_age, 0.0, traj.getTotalDuration());
    EXPECT_DOUBLE_EQ(tau, duration);
    const V2 end_pos = traj.getPos(tau);
    const V2 end_vel = traj.getVel(tau);
    const V2 end_acc = traj.getAcc(tau);
    EXPECT_NEAR(end_pos.x(), 2.0, 1e-9);
    EXPECT_NEAR(end_pos.y(), 0.0, 1e-9);
    EXPECT_NEAR(end_vel.norm(), 0.0, 1e-9);

    // 机器人就在终点附近：跟踪分支，头状态 = 末端状态。
    const auto h = handoff(end_pos, end_vel, end_acc, V2(1.9, 0.0), V2::Zero());
    EXPECT_EQ(h.reason, pb_minco::HandoffReason::kTrackingReference);
    EXPECT_TRUE(h.position.isApprox(V2(2.0, 0.0), 1e-9));
    EXPECT_NEAR(h.velocity.norm(), 0.0, 1e-9);
}

namespace {
std::vector<V2> straightPath(double length, double step) {
    std::vector<V2> pts;
    const int n = static_cast<int>(std::lround(length / step));
    for (int i = 0; i <= n; ++i) pts.emplace_back(i * step, 0.0);
    return pts;
}
}  // namespace

TEST(HeadSplice, AheadHeadSplicesAfterProjectionNoBackwardStep) {
    const auto pts = straightPath(5.0, 0.025);
    const V2 head(0.3, 0.02);
    const std::size_t idx = pb_minco::firstPathIndexAfterHead(pts, head);
    ASSERT_GE(idx, 1u);
    ASSERT_LT(idx, pts.size());
    EXPECT_GE(pts[idx].x(), 0.3 - 1e-9);
    EXPECT_LE(pts[idx].x(), 0.3 + 0.025 + 1e-9);
    EXPECT_LT(pts[idx - 1].x(), 0.3 + 1e-9);
    // head 之后的 x 序列严格递增
    std::vector<double> xs{head.x()};
    for (std::size_t i = idx; i < pts.size(); ++i) xs.push_back(pts[i].x());
    for (std::size_t i = 1; i < xs.size(); ++i) {
        EXPECT_GT(xs[i], xs[i - 1]) << i;
    }
}

TEST(HeadSplice, HeadAtPathStartKeepsIndexOne) {
    const auto pts = straightPath(5.0, 0.025);
    EXPECT_EQ(pb_minco::firstPathIndexAfterHead(pts, V2(0.0, 0.0)), 1u);
    EXPECT_EQ(pb_minco::firstPathIndexAfterHead(pts, V2(0.0, 0.03)), 1u);
}

TEST(HeadSplice, LoopingPathSplicesIntoOutgoingLeg) {
    // 出：(0,0)->(2,0)；回：(2,0.05)->(-0.5,0.05)，经过原点附近。
    std::vector<V2> pts;
    for (int i = 0; i <= 80; ++i) pts.emplace_back(i * 0.025, 0.0);
    for (int i = 0; i <= 100; ++i) pts.emplace_back(2.0 - i * 0.025, 0.05);
    const V2 head(0.3, 0.0);
    const std::size_t idx = pb_minco::firstPathIndexAfterHead(pts, head);
    EXPECT_LE(idx, 80u);
    EXPECT_NEAR(pts[idx].x(), 0.3, 0.025 + 1e-9);
    EXPECT_NEAR(pts[idx].y(), 0.0, 1e-12);
}

TEST(HeadSplice, HeadBeyondShortPathKeepsGoalPoint) {
    const auto pts = straightPath(0.2, 0.025);
    EXPECT_EQ(pb_minco::firstPathIndexAfterHead(pts, V2(0.5, 0.0)),
              pts.size() - 1);
    // 两点路径：与旧行为一致
    const std::vector<V2> two{V2(0, 0), V2(1, 0)};
    EXPECT_EQ(pb_minco::firstPathIndexAfterHead(two, V2(0.9, 0.0)), 1u);
}

TEST(PositionVelocity, ParkedRobotWithPositionJitterReadsNearZero) {
    // 静止录包水平：位置抖动 ±1 cm，37 Hz。差分速度必须低于 0.1 m/s 死区。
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

