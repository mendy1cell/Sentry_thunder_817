// Copyright 2026 Jinbo Liu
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

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>

#include "pb_nav2_plugins/behaviors/back_up_free_space.hpp"

namespace
{

constexpr double kTol = 1e-9;

TEST(RotateMapDirToBody, IdentityAtZeroYaw)
{
  const auto v = pb_nav2_behaviors::rotateMapDirToBody(Eigen::Vector2d(1.0, 0.0), 0.0);
  EXPECT_NEAR(v.x(), 1.0, kTol);
  EXPECT_NEAR(v.y(), 0.0, kTol);
}

TEST(RotateMapDirToBody, QuarterTurnPositiveYaw)
{
  // Robot yawed +90 deg in map: map +X points along body -Y
  const auto v = pb_nav2_behaviors::rotateMapDirToBody(Eigen::Vector2d(1.0, 0.0), M_PI / 2.0);
  EXPECT_NEAR(v.x(), 0.0, kTol);
  EXPECT_NEAR(v.y(), -1.0, kTol);
}

TEST(RotateMapDirToBody, QuarterTurnNegativeYaw)
{
  // Robot yawed -90 deg in map: map +X points along body +Y
  const auto v = pb_nav2_behaviors::rotateMapDirToBody(Eigen::Vector2d(1.0, 0.0), -M_PI / 2.0);
  EXPECT_NEAR(v.x(), 0.0, kTol);
  EXPECT_NEAR(v.y(), 1.0, kTol);
}

TEST(RotateMapDirToBody, HalfTurn)
{
  const auto v = pb_nav2_behaviors::rotateMapDirToBody(Eigen::Vector2d(1.0, 0.0), M_PI);
  EXPECT_NEAR(v.x(), -1.0, kTol);
  EXPECT_NEAR(v.y(), 0.0, kTol);
}

TEST(RotateMapDirToBody, PreservesNorm)
{
  const Eigen::Vector2d map_dir(0.6, -0.8);  // unit length
  const double yaw = 1.234;
  const auto v = pb_nav2_behaviors::rotateMapDirToBody(map_dir, yaw);
  EXPECT_NEAR(v.norm(), map_dir.norm(), kTol);
}

}  // namespace
