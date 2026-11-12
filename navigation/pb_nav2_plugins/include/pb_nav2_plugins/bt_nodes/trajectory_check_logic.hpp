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

#ifndef PB_NAV2_PLUGINS__BT_NODES__TRAJECTORY_CHECK_LOGIC_HPP_
#define PB_NAV2_PLUGINS__BT_NODES__TRAJECTORY_CHECK_LOGIC_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace pb_nav2_plugins
{

/// Why IsTrajectoryStillGood asks for a MINCO re-solve (None = keep the trajectory).
enum class ResolveReason {
  None = 0,
  NoTrajectory,
  PathChanged,
  TooOld,
  TooShort,
  Collision,
  Disabled,
};

/**
 * @brief Piecewise quintic trajectory exactly as published on MincoTrajectory.
 *
 * Per segment 12 coefficients: x then y, each [c5, c4, c3, c2, c1, c0] (highest
 * power first), p(t) = c5 t^5 + ... + c0, t local to the segment.
 */
struct PolyTrajectory
{
  double start_time{0.0};  ///< absolute start [s]
  std::vector<double> durations;
  std::vector<double> coeffs;  ///< durations.size() * 12

  bool valid() const { return !durations.empty() && coeffs.size() == durations.size() * 12; }

  double totalDuration() const
  {
    double s = 0.0;
    for (double d : durations) {
      s += d;
    }
    return s;
  }

  /// Position at time `t_rel` since start_time (clamped to [0, total]).
  void position(double t_rel, double & x, double & y) const
  {
    if (t_rel < 0.0) {
      t_rel = 0.0;
    }
    std::size_t i = 0;
    while (i + 1 < durations.size() && t_rel > durations[i]) {
      t_rel -= durations[i];
      ++i;
    }
    t_rel = std::min(t_rel, durations[i]);
    const double * c = &coeffs[i * 12];
    x = horner(c, t_rel);
    y = horner(c + 6, t_rel);
  }

private:
  static double horner(const double * c, double t)
  {
    return ((((c[0] * t + c[1]) * t + c[2]) * t + c[3]) * t + c[4]) * t + c[5];
  }
};

/// Read-only view of a row-major cost grid (nav2_msgs/Costmap layout).
struct CostGridView
{
  double origin_x{0.0};
  double origin_y{0.0};
  double resolution{0.0};
  uint32_t size_x{0};
  uint32_t size_y{0};
  const uint8_t * data{nullptr};

  /// Cost at world (x, y), or -1 outside the grid.
  int costAt(double x, double y) const
  {
    if (data == nullptr || resolution <= 0.0) {
      return -1;
    }
    const double fx = std::floor((x - origin_x) / resolution);
    const double fy = std::floor((y - origin_y) / resolution);
    if (fx < 0.0 || fy < 0.0 || fx >= size_x || fy >= size_y) {
      return -1;
    }
    return data[static_cast<std::size_t>(fy) * size_x + static_cast<std::size_t>(fx)];
  }
};

/**
 * @brief True if the trajectory, sampled every `step` s over
 *        [t_from, t_from + horizon] (seconds since traj start, clipped to the
 *        trajectory), touches a cell with cost >= lethal_cost. Cost 255 (unknown)
 *        and cells outside the grid are treated as safe. (x, y) is transformed by
 *        the optional 2D rigid map (yaw, tx, ty) before the grid lookup.
 */
inline bool trajectoryHitsLethal(
  const PolyTrajectory & traj, const CostGridView & grid, double t_from, double horizon,
  int lethal_cost, double step = 0.05, double yaw = 0.0, double tx = 0.0, double ty = 0.0)
{
  if (!traj.valid()) {
    return false;
  }
  const double total = traj.totalDuration();
  const double cy = std::cos(yaw);
  const double sy = std::sin(yaw);
  const double t_begin = std::max(0.0, t_from);
  const double t_end = std::min(total, t_from + horizon);
  for (double t = t_begin; t <= t_end + 1e-9; t += step) {
    double x, y;
    traj.position(t, x, y);
    const double wx = cy * x - sy * y + tx;
    const double wy = sy * x + cy * y + ty;
    const int c = grid.costAt(wx, wy);
    if (c >= lethal_cost && c != 255) {
      return true;
    }
  }
  return false;
}

/// Everything the decision needs; filled by the BT node from ROS state.
struct TrajectoryCheckInput
{
  bool enabled{true};
  bool have_trajectory{false};
  bool path_changed{false};  ///< global_path stamp/size differs from the one at last FAILURE
  double age{0.0};           ///< now - start_time [s]
  double remaining{0.0};     ///< start_time + total - now [s]
  bool traj_ends_at_path_end{false};
  bool collision_ahead{false};
  double max_age{1.0};
  double min_remaining{3.0};
};

inline ResolveReason decideResolve(const TrajectoryCheckInput & in)
{
  if (!in.enabled) {
    return ResolveReason::Disabled;
  }
  if (!in.have_trajectory) {
    return ResolveReason::NoTrajectory;
  }
  if (in.path_changed) {
    return ResolveReason::PathChanged;
  }
  if (in.age > in.max_age) {
    return ResolveReason::TooOld;
  }
  if (in.remaining < in.min_remaining && !in.traj_ends_at_path_end) {
    return ResolveReason::TooShort;
  }
  if (in.collision_ahead) {
    return ResolveReason::Collision;
  }
  return ResolveReason::None;
}

}  // namespace pb_nav2_plugins

#endif  // PB_NAV2_PLUGINS__BT_NODES__TRAJECTORY_CHECK_LOGIC_HPP_
