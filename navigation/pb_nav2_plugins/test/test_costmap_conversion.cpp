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

#include "pb_nav2_plugins/bt_nodes/costmap_conversion.hpp"

TEST(CostmapConversion, CopiesMetadataAndData)
{
  nav2_msgs::msg::Costmap msg;
  msg.header.frame_id = "map";
  msg.metadata.size_x = 3;
  msg.metadata.size_y = 2;
  msg.metadata.resolution = 0.05f;
  msg.metadata.origin.position.x = -1.5;
  msg.metadata.origin.position.y = 2.0;
  msg.data = {0, 1, 253, 254, 255, 128};

  const auto g = pb_nav2_plugins::costmapMsgToGrid(msg);
  EXPECT_EQ(g.size_x, 3u);
  EXPECT_EQ(g.size_y, 2u);
  EXPECT_NEAR(g.resolution, 0.05, 1e-6);
  EXPECT_DOUBLE_EQ(g.origin_x, -1.5);
  EXPECT_DOUBLE_EQ(g.origin_y, 2.0);
  ASSERT_EQ(g.data.size(), 6u);
  EXPECT_EQ(g.data[2], 253);
  EXPECT_EQ(g.data[4], 255);
  EXPECT_EQ(g.data[5], 128);
}

TEST(CostmapConversion, EmptyMessageGivesEmptyGrid)
{
  const auto g = pb_nav2_plugins::costmapMsgToGrid(nav2_msgs::msg::Costmap());
  EXPECT_EQ(g.size_x, 0u);
  EXPECT_TRUE(g.data.empty());
}
