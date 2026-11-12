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

#include "pb_nav2_plugins/bt_nodes/goal_snap_logic.hpp"

namespace
{
using pb_nav2_plugins::CostGrid;
using pb_nav2_plugins::snapGoal;

// 20x20 grid, 0.1 m cells, origin (0,0), all free.
CostGrid freeGrid()
{
  CostGrid g;
  g.resolution = 0.1;
  g.size_x = 20;
  g.size_y = 20;
  g.data.assign(400, 0);
  return g;
}

TEST(SnapGoal, AcceptableGoalUnchanged)
{
  auto r = snapGoal(freeGrid(), 1.03, 1.07, 0.5, 128);
  EXPECT_FALSE(r.snapped);
  EXPECT_DOUBLE_EQ(r.x, 1.03);
  EXPECT_DOUBLE_EQ(r.y, 1.07);
}

TEST(SnapGoal, InflatedGoalMovesToNearestFreeCell)
{
  CostGrid g = freeGrid();
  // Block cells x in [8,10], y = 10 (a 3-cell bar), goal in cell (9,10).
  for (int x = 8; x <= 10; ++x) {
    g.data[10 * 20 + x] = 253;
  }
  auto r = snapGoal(g, 0.95, 1.05, 0.5, 128);
  ASSERT_TRUE(r.snapped);
  // Nearest free centres are the cells above/below (9,9) / (9,11): centre (0.95, 0.95 or 1.15).
  EXPECT_NEAR(r.x, 0.95, 1e-9);
  EXPECT_TRUE(std::abs(r.y - 0.95) < 1e-9 || std::abs(r.y - 1.15) < 1e-9);
  EXPECT_LE(std::hypot(r.x - 0.95, r.y - 1.05), 0.5);
}

TEST(SnapGoal, AllBlockedWithinRadiusUnchanged)
{
  CostGrid g = freeGrid();
  g.data.assign(400, 253);
  auto r = snapGoal(g, 1.0, 1.0, 0.5, 128);
  EXPECT_FALSE(r.snapped);
  EXPECT_DOUBLE_EQ(r.x, 1.0);
  EXPECT_DOUBLE_EQ(r.y, 1.0);
}

TEST(SnapGoal, OutsideMapUnchanged)
{
  auto r = snapGoal(freeGrid(), 5.0, 5.0, 0.5, 128);
  EXPECT_FALSE(r.snapped);
  r = snapGoal(freeGrid(), -0.2, 1.0, 0.5, 128);
  EXPECT_FALSE(r.snapped);
}

TEST(SnapGoal, UnknownCellIsAcceptable)
{
  CostGrid g = freeGrid();
  g.data[10 * 20 + 9] = 255;
  auto r = snapGoal(g, 0.95, 1.05, 0.5, 128);
  EXPECT_FALSE(r.snapped);
}

TEST(SnapGoal, MaxCostBoundary)
{
  CostGrid g = freeGrid();
  g.data[10 * 20 + 9] = 127;
  EXPECT_FALSE(snapGoal(g, 0.95, 1.05, 0.5, 128).snapped);
  g.data[10 * 20 + 9] = 128;
  EXPECT_TRUE(snapGoal(g, 0.95, 1.05, 0.5, 128).snapped);
}

TEST(SnapGoal, MalformedGridUnchanged)
{
  CostGrid g = freeGrid();
  g.data.resize(10);
  EXPECT_FALSE(snapGoal(g, 1.0, 1.0, 0.5, 128).snapped);
}

}  // namespace
