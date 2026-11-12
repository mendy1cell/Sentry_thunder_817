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

#include <cmath>
#include <vector>

#include "pb_nav2_plugins/bt_nodes/trajectory_check_logic.hpp"

namespace
{
using pb_nav2_plugins::CostGridView;
using pb_nav2_plugins::decideResolve;
using pb_nav2_plugins::PolyTrajectory;
using pb_nav2_plugins::ResolveReason;
using pb_nav2_plugins::TrajectoryCheckInput;
using pb_nav2_plugins::trajectoryHitsLethal;

// Two segments (1 s, 2 s). Coefficients are [c5..c0] per axis, x first then y.
// seg0: x = 2 t + 1 + 3 t^2 + t^5 ; y = -t^3 * 4 + 0.5
// seg1: x = 0.25 t^4 - t + 7       ; y = 2 t^5 + 3 t^2 + 1
PolyTrajectory handBuilt()
{
  PolyTrajectory t;
  t.start_time = 100.0;
  t.durations = {1.0, 2.0};
  t.coeffs = {
    1, 0,    0, 3, 2,  1, 0, 0, -4, 0, 0, 0.5,  //
    0, 0.25, 0, 0, -1, 7, 2, 0, 0,  3, 0, 1,
  };
  return t;
}

TEST(PolyTrajectory, MatchesHandBuiltPolynomialInEverySegment)
{
  const auto t = handBuilt();
  ASSERT_TRUE(t.valid());
  EXPECT_DOUBLE_EQ(t.totalDuration(), 3.0);
  double x, y;
  t.position(0.0, x, y);
  EXPECT_NEAR(x, 1.0, 1e-12);
  EXPECT_NEAR(y, 0.5, 1e-12);
  const double a = 0.7;
  t.position(a, x, y);
  EXPECT_NEAR(x, std::pow(a, 5) + 3 * a * a + 2 * a + 1, 1e-12);
  EXPECT_NEAR(y, -4 * std::pow(a, 3) + 0.5, 1e-12);
  const double b = 1.5;  // local t = 0.5 in seg1
  t.position(b, x, y);
  const double l = 0.5;
  EXPECT_NEAR(x, 0.25 * std::pow(l, 4) - l + 7, 1e-12);
  EXPECT_NEAR(y, 2 * std::pow(l, 5) + 3 * l * l + 1, 1e-12);
}

TEST(PolyTrajectory, ClampsOutsideRange)
{
  const auto t = handBuilt();
  double x0, y0, x1, y1, xe, ye, xb, yb;
  t.position(-5.0, x0, y0);
  t.position(0.0, x1, y1);
  EXPECT_DOUBLE_EQ(x0, x1);
  EXPECT_DOUBLE_EQ(y0, y1);
  t.position(3.0, xe, ye);
  t.position(99.0, xb, yb);
  EXPECT_DOUBLE_EQ(xe, xb);
  EXPECT_DOUBLE_EQ(ye, yb);
  EXPECT_NEAR(xe, 0.25 * 16 - 2 + 7, 1e-12);  // seg1 at l = 2
}

// Straight line along x: x = 2 t (seg of 5 s), y = 0.
PolyTrajectory line()
{
  PolyTrajectory t;
  t.start_time = 0.0;
  t.durations = {5.0};
  t.coeffs = {0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 0, 0};
  return t;
}

// 10 m x 2 m grid, 0.1 m cells, origin (0,-1); cost `fill` everywhere.
struct Grid
{
  std::vector<uint8_t> d = std::vector<uint8_t>(100 * 20, 0);
  CostGridView view()
  {
    CostGridView v;
    v.origin_x = 0.0;
    v.origin_y = -1.0;
    v.resolution = 0.1;
    v.size_x = 100;
    v.size_y = 20;
    v.data = d.data();
    return v;
  }
  void set(double x, double y, uint8_t c)
  {
    d[static_cast<size_t>((y + 1.0) / 0.1) * 100 + static_cast<size_t>(x / 0.1)] = c;
  }
};

TEST(TrajectoryHitsLethal, DetectsObstacleInsideHorizonOnly)
{
  Grid g;
  g.set(6.05, 0.0, 253);  // reached by the line at t = 3.025 s
  const auto t = line();
  EXPECT_TRUE(trajectoryHitsLethal(t, g.view(), 0.0, 4.0, 253));
  EXPECT_FALSE(trajectoryHitsLethal(t, g.view(), 0.0, 2.0, 253));  // horizon ends at x = 4
  EXPECT_FALSE(trajectoryHitsLethal(t, g.view(), 3.5, 1.0, 253));  // already past it
}

TEST(TrajectoryHitsLethal, UnknownAndOutsideAreSafe)
{
  Grid g;
  g.set(2.05, 0.0, 255);  // unknown
  const auto t = line();
  EXPECT_FALSE(trajectoryHitsLethal(t, g.view(), 0.0, 5.0, 253));
  // 5 s * 2 m/s = 10 m reaches the grid edge exactly; shorten the grid instead.
  auto v = g.view();
  v.size_x = 20;  // only x < 2 m known
  g.set(1.05, 0.0, 100);
  EXPECT_FALSE(trajectoryHitsLethal(t, v, 0.0, 5.0, 253));
}

TEST(TrajectoryHitsLethal, LethalThresholdAndTransform)
{
  Grid g;
  g.set(3.05, 0.0, 253);
  const auto t = line();
  EXPECT_FALSE(trajectoryHitsLethal(t, g.view(), 0.0, 5.0, 254));
  EXPECT_TRUE(trajectoryHitsLethal(t, g.view(), 0.0, 5.0, 200));
  // Trajectory expressed 1 m behind the grid frame: shift tx = +1 moves hits forward.
  EXPECT_TRUE(trajectoryHitsLethal(t, g.view(), 0.0, 5.0, 253, 0.05, 0.0, 1.0, 0.0));
  Grid g2;
  g2.set(1.05, 0.0, 253);  // would be hit at t=0.525 un-shifted; shifted by +5 m it is skipped
  EXPECT_FALSE(trajectoryHitsLethal(t, g2.view(), 0.0, 5.0, 253, 0.05, 0.0, 5.0, 0.0));
}

TrajectoryCheckInput good()
{
  TrajectoryCheckInput in;
  in.have_trajectory = true;
  in.age = 0.4;
  in.remaining = 5.0;
  return in;
}

TEST(DecideResolve, KeepsGoodTrajectory) { EXPECT_EQ(decideResolve(good()), ResolveReason::None); }

TEST(DecideResolve, EachConditionTriggers)
{
  auto in = good();
  in.enabled = false;
  EXPECT_EQ(decideResolve(in), ResolveReason::Disabled);
  in = good();
  in.have_trajectory = false;
  EXPECT_EQ(decideResolve(in), ResolveReason::NoTrajectory);
  in = good();
  in.path_changed = true;
  EXPECT_EQ(decideResolve(in), ResolveReason::PathChanged);
  in = good();
  in.age = 1.01;
  EXPECT_EQ(decideResolve(in), ResolveReason::TooOld);
  in = good();
  in.remaining = 2.9;
  EXPECT_EQ(decideResolve(in), ResolveReason::TooShort);
  in = good();
  in.collision_ahead = true;
  EXPECT_EQ(decideResolve(in), ResolveReason::Collision);
}

TEST(DecideResolve, ShortTrajectoryAtPathEndIsFine)
{
  auto in = good();
  in.remaining = 0.5;
  in.traj_ends_at_path_end = true;
  EXPECT_EQ(decideResolve(in), ResolveReason::None);
}

}  // namespace
