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

#ifndef PB_NAV2_PLUGINS__BT_NODES__GOAL_SNAP_LOGIC_HPP_
#define PB_NAV2_PLUGINS__BT_NODES__GOAL_SNAP_LOGIC_HPP_

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace pb_nav2_plugins
{

/// Minimal view of a nav2_msgs/Costmap (row-major, data[y * size_x + x], 255 = unknown).
struct CostGrid
{
  double origin_x{0.0};
  double origin_y{0.0};
  double resolution{0.05};
  unsigned int size_x{0};
  unsigned int size_y{0};
  std::vector<uint8_t> data;
};

struct SnapResult
{
  double x;
  double y;
  bool snapped;  ///< true if (x, y) differs from the requested goal
};

/// A cell is acceptable if its cost is below max_cost, or unknown (255).
inline bool cellAcceptable(uint8_t cost, int max_cost)
{
  return cost == 255 || static_cast<int>(cost) < max_cost;
}

/**
 * @brief Move the goal to the nearest acceptable cell centre within `radius`.
 *
 * Returns the goal unchanged when its cell is acceptable, when it lies outside
 * the grid, when the grid is malformed, or when no acceptable cell exists
 * within the radius.
 */
inline SnapResult snapGoal(const CostGrid & grid, double gx, double gy, double radius, int max_cost)
{
  const SnapResult unchanged{gx, gy, false};
  if (
    grid.resolution <= 0.0 || grid.size_x == 0 || grid.size_y == 0 ||
    grid.data.size() < static_cast<std::size_t>(grid.size_x) * grid.size_y) {
    return unchanged;
  }
  const double fx = (gx - grid.origin_x) / grid.resolution;
  const double fy = (gy - grid.origin_y) / grid.resolution;
  if (fx < 0.0 || fy < 0.0) {
    return unchanged;
  }
  const int64_t mx = static_cast<int64_t>(fx);
  const int64_t my = static_cast<int64_t>(fy);
  if (mx >= static_cast<int64_t>(grid.size_x) || my >= static_cast<int64_t>(grid.size_y)) {
    return unchanged;
  }
  auto at = [&](int64_t x, int64_t y) {
    return grid.data[static_cast<std::size_t>(y) * grid.size_x + x];
  };
  if (cellAcceptable(at(mx, my), max_cost)) {
    return unchanged;
  }
  const int64_t r_cells = static_cast<int64_t>(std::ceil(radius / grid.resolution));
  double best_d2 = radius * radius;
  bool found = false;
  double bx = gx;
  double by = gy;
  for (int64_t y = my - r_cells; y <= my + r_cells; ++y) {
    for (int64_t x = mx - r_cells; x <= mx + r_cells; ++x) {
      if (
        x < 0 || y < 0 || x >= static_cast<int64_t>(grid.size_x) ||
        y >= static_cast<int64_t>(grid.size_y)) {
        continue;
      }
      if (!cellAcceptable(at(x, y), max_cost)) {
        continue;
      }
      const double cx = grid.origin_x + (static_cast<double>(x) + 0.5) * grid.resolution;
      const double cy = grid.origin_y + (static_cast<double>(y) + 0.5) * grid.resolution;
      const double d2 = (cx - gx) * (cx - gx) + (cy - gy) * (cy - gy);
      if (d2 <= best_d2) {
        best_d2 = d2;
        bx = cx;
        by = cy;
        found = true;
      }
    }
  }
  if (!found) {
    return unchanged;
  }
  return {bx, by, true};
}

}  // namespace pb_nav2_plugins

#endif  // PB_NAV2_PLUGINS__BT_NODES__GOAL_SNAP_LOGIC_HPP_
