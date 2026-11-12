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

#include <vector>

#include "pb_nav2_plugins/bt_nodes/path_validity_logic.hpp"

namespace
{
using pb_nav2_plugins::countBlockingAhead;
using pb_nav2_plugins::FailureDebouncer;

// Straight path along +x, 1 m spacing, 11 poses (x = 0..10).
std::vector<geometry_msgs::msg::PoseStamped> line()
{
  std::vector<geometry_msgs::msg::PoseStamped> p(11);
  for (size_t i = 0; i < p.size(); ++i) {
    p[i].pose.position.x = static_cast<double>(i);
  }
  return p;
}

TEST(CountBlockingAhead, InvalidAheadWithinDistanceCounts)
{
  EXPECT_EQ(countBlockingAhead(line(), 2.0, 0.0, {4, 5}, 2.5), 1);  // idx4 at 2 m; idx5 at 3 m
}

TEST(CountBlockingAhead, InvalidBehindRobotIgnored)
{
  EXPECT_EQ(countBlockingAhead(line(), 5.0, 0.0, {1, 2}, 3.0), 0);
}

TEST(CountBlockingAhead, InvalidBeyondDistanceIgnored)
{
  EXPECT_EQ(countBlockingAhead(line(), 0.0, 0.0, {8}, 3.0), 0);
}

TEST(CountBlockingAhead, EmptyPathOrIndices)
{
  EXPECT_EQ(countBlockingAhead({}, 0.0, 0.0, {1}, 3.0), 0);
  EXPECT_EQ(countBlockingAhead(line(), 0.0, 0.0, {}, 3.0), 0);
}

TEST(CountBlockingAhead, OutOfRangeIndicesIgnored)
{
  EXPECT_EQ(countBlockingAhead(line(), 0.0, 0.0, {-1, 11, 100}, 3.0), 0);
}

TEST(CountBlockingAhead, RobotOffPathUsesClosestPose)
{
  // Robot 5 m beside the path at x=6: closest pose is idx 6.
  EXPECT_EQ(countBlockingAhead(line(), 6.0, 5.0, {7}, 3.0), 1);
  EXPECT_EQ(countBlockingAhead(line(), 6.0, 5.0, {3}, 3.0), 0);
}

TEST(FailureDebouncer, TripsOnlyAfterNConsecutive)
{
  FailureDebouncer d(3);
  EXPECT_FALSE(d.update(true));
  EXPECT_FALSE(d.update(true));
  EXPECT_TRUE(d.update(true));
  EXPECT_TRUE(d.update(true));  // stays tripped while still blocked
}

TEST(FailureDebouncer, ValidObservationResets)
{
  FailureDebouncer d(3);
  d.update(true);
  d.update(true);
  EXPECT_FALSE(d.update(false));
  EXPECT_FALSE(d.update(true));
  EXPECT_FALSE(d.update(true));
  EXPECT_TRUE(d.update(true));
}

TEST(FailureDebouncer, PathChangeResets)
{
  FailureDebouncer d(3);
  d.observePath(1, 0, 10);
  d.update(true);
  d.update(true);
  EXPECT_FALSE(d.observePath(1, 0, 10));  // same path: keep counting
  EXPECT_EQ(d.count(), 2);
  EXPECT_TRUE(d.observePath(2, 0, 10));  // new stamp
  EXPECT_EQ(d.count(), 0);
  d.update(true);
  EXPECT_TRUE(d.observePath(2, 0, 11));  // new size
  EXPECT_EQ(d.count(), 0);
}

TEST(FailureDebouncer, OneIsStockBehaviourAndClampsInvalid)
{
  FailureDebouncer one(1);
  EXPECT_TRUE(one.update(true));
  FailureDebouncer zero(0);
  EXPECT_EQ(zero.threshold(), 1);
  EXPECT_TRUE(zero.update(true));
}

}  // namespace
