// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// isPathSmoothable 纯函数单测（nav-stack-repair Todo 10）
// 四用例：空路径 / 单 pose / 恰好 min_waypoints / 大于 min_waypoints

#include <gtest/gtest.h>

#include <cstddef>

#include <nav_msgs/msg/path.hpp>

#include "pb_minco_smoother/minco_smoother.hpp"

namespace {

nav_msgs::msg::Path makePath(std::size_t pose_count) {
    nav_msgs::msg::Path path;
    path.poses.resize(pose_count);
    return path;
}

}  // namespace

TEST(IsPathSmoothable, EmptyPathIsNotSmoothable) {
    nav_msgs::msg::Path path;
    EXPECT_FALSE(pb_minco::MincoSmoother::isPathSmoothable(path, 3));
}

TEST(IsPathSmoothable, SinglePoseIsNotSmoothable) {
    const nav_msgs::msg::Path path = makePath(1);
    EXPECT_FALSE(pb_minco::MincoSmoother::isPathSmoothable(path, 3));
}

TEST(IsPathSmoothable, ExactlyMinWaypointsIsSmoothable) {
    const nav_msgs::msg::Path path = makePath(3);
    EXPECT_TRUE(pb_minco::MincoSmoother::isPathSmoothable(path, 3));
}

TEST(IsPathSmoothable, MoreThanMinWaypointsIsSmoothable) {
    const nav_msgs::msg::Path path = makePath(10);
    EXPECT_TRUE(pb_minco::MincoSmoother::isPathSmoothable(path, 3));
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
