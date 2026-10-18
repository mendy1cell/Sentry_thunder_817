// Copyright 2025 Jinbo Liu
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/**
 * @file test_mpc_clamp.cpp
 * @brief clampTwistBySpeedLimit 纯函数单元测试
 *
 * 覆盖统一绝对 m/s 限制、不限 (0) 和非法负值（按不限处理）。
 */

#include <gtest/gtest.h>

#include <tuple>

#include "hero_mpc_controller/hero_mpc_controller.hpp"

namespace {

using hero_mpc_controller::clampTwistBySpeedLimit;

// 测试基准: 最大线速 2.4 m/s, 最大角速 2.8 rad/s
constexpr double kMaxLinear = 2.4;
constexpr double kMaxAngular = 2.8;

}  // namespace

TEST(ClampTwistBySpeedLimit, AbsoluteLinearLimit) {
    // 动态限速函数接收已经归一化后的绝对线速度上限。
    auto [vx, vy, w] =
        clampTwistBySpeedLimit(2.0, 0.0, 3.0, kMaxLinear, kMaxAngular, 1.2);
    EXPECT_DOUBLE_EQ(vx, 1.2);
    EXPECT_DOUBLE_EQ(vy, 0.0);
    EXPECT_DOUBLE_EQ(w, 2.8);
}

TEST(ClampTwistBySpeedLimit, AbsoluteClampsDiagonalLinearPreservingDirection) {
    // 合成速度 (2.0, 1.5) 模长 2.5 > 1.2 → 等比缩放到 1.2，方向不变
    auto [vx, vy, w] =
        clampTwistBySpeedLimit(2.0, 1.5, 0.5, kMaxLinear, kMaxAngular, 1.2);
    EXPECT_DOUBLE_EQ(std::hypot(vx, vy), 1.2);
    EXPECT_DOUBLE_EQ(vx, 2.0 * 1.2 / 2.5);
    EXPECT_DOUBLE_EQ(vy, 1.5 * 1.2 / 2.5);
    EXPECT_DOUBLE_EQ(w, 0.5);  // 在基础角速度上限内，不受影响
}

TEST(ClampTwistBySpeedLimit, AbsoluteBelowLimitPassesThrough) {
    // 输入在线速度上限内 → 原样返回（角速度按基础上限钳制）
    auto [vx, vy, w] =
        clampTwistBySpeedLimit(0.5, 0.5, -1.0, kMaxLinear, kMaxAngular, 1.2);
    EXPECT_DOUBLE_EQ(vx, 0.5);
    EXPECT_DOUBLE_EQ(vy, 0.5);
    EXPECT_DOUBLE_EQ(w, -1.0);

    auto [vx2, vy2, w2] =
        clampTwistBySpeedLimit(1.0, 0.0, -3.0, kMaxLinear, kMaxAngular, 1.2);
    EXPECT_DOUBLE_EQ(vx2, 1.0);
    EXPECT_DOUBLE_EQ(vy2, 0.0);
    EXPECT_DOUBLE_EQ(w2, -kMaxAngular);
}

TEST(ClampTwistBySpeedLimit, AbsoluteCapsLinearOnly) {
    // limit=1.5 (>1): 线速钳到 1.5 m/s；omega 不受线速 limit 影响，
    // 仍按 max_angular=2.8 限幅
    auto [vx, vy, w] =
        clampTwistBySpeedLimit(2.0, 0.0, 3.0, kMaxLinear, kMaxAngular, 1.5);
    EXPECT_DOUBLE_EQ(vx, 1.5);
    EXPECT_DOUBLE_EQ(vy, 0.0);
    EXPECT_DOUBLE_EQ(w, 2.8);
}

TEST(ClampTwistBySpeedLimit, ZeroLimitIsUnlimited) {
    auto [vx, vy, w] =
        clampTwistBySpeedLimit(2.0, 0.0, 3.0, kMaxLinear, kMaxAngular, 0.0);
    EXPECT_DOUBLE_EQ(vx, 2.0);
    EXPECT_DOUBLE_EQ(vy, 0.0);
    EXPECT_DOUBLE_EQ(w, 3.0);
}

TEST(ClampTwistBySpeedLimit, NegativeLimitTreatedAsUnlimited) {
    // 非法负值：按不限处理
    auto [vx, vy, w] =
        clampTwistBySpeedLimit(2.0, 0.0, 3.0, kMaxLinear, kMaxAngular, -1.0);
    EXPECT_DOUBLE_EQ(vx, 2.0);
    EXPECT_DOUBLE_EQ(vy, 0.0);
    EXPECT_DOUBLE_EQ(w, 3.0);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
