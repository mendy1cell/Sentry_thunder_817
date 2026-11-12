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

#ifndef PB_NAV2_PLUGINS__BT_NODES__PATH_VALIDITY_LOGIC_HPP_
#define PB_NAV2_PLUGINS__BT_NODES__PATH_VALIDITY_LOGIC_HPP_

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"

namespace pb_nav2_plugins
{

/**
 * @brief Count the invalid path poses that lie within `ahead_m` metres of arc
 *        length in front of the robot.
 *
 * "Front" starts at the path pose closest to (robot_x, robot_y) and is measured
 * as accumulated arc length along the path. Invalid indices before that pose,
 * beyond `ahead_m`, or outside [0, poses.size()) are ignored. An empty path
 * yields 0. If the robot is far from the path the closest pose is still used.
 */
inline int countBlockingAhead(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses, double robot_x, double robot_y,
  const std::vector<int64_t> & invalid_indices, double ahead_m)
{
  if (poses.empty() || invalid_indices.empty()) {
    return 0;
  }
  std::size_t closest = 0;
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < poses.size(); ++i) {
    const double dx = poses[i].pose.position.x - robot_x;
    const double dy = poses[i].pose.position.y - robot_y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best) {
      best = d2;
      closest = i;
    }
  }
  // Arc length from the closest pose to every later pose.
  std::vector<double> arc(poses.size(), 0.0);
  for (std::size_t i = closest + 1; i < poses.size(); ++i) {
    arc[i] = arc[i - 1] + std::hypot(
                            poses[i].pose.position.x - poses[i - 1].pose.position.x,
                            poses[i].pose.position.y - poses[i - 1].pose.position.y);
  }
  int count = 0;
  for (const int64_t idx : invalid_indices) {
    if (idx < 0 || static_cast<std::size_t>(idx) >= poses.size()) {
      continue;
    }
    const std::size_t u = static_cast<std::size_t>(idx);
    if (u < closest) {
      continue;
    }
    if (arc[u] <= ahead_m) {
      ++count;
    }
  }
  return count;
}

/**
 * @brief Counts consecutive "blocked" observations; trips after N in a row.
 *
 * consecutive_failures <= 1 trips on the first blocked observation, which is
 * the stock IsPathValid behaviour. The counter is cleared by a valid
 * observation and whenever the observed path changes (stamp or pose count).
 */
class FailureDebouncer
{
public:
  explicit FailureDebouncer(int consecutive_failures = 3)
  : threshold_(consecutive_failures < 1 ? 1 : consecutive_failures)
  {
  }

  /// Clears the counter if the path identity changed. Returns true if cleared by a change.
  bool observePath(int32_t stamp_sec, uint32_t stamp_nanosec, std::size_t pose_count)
  {
    if (!have_key_ || stamp_sec != key_sec_ || stamp_nanosec != key_nsec_ || pose_count != key_n_) {
      have_key_ = true;
      key_sec_ = stamp_sec;
      key_nsec_ = stamp_nanosec;
      key_n_ = pose_count;
      count_ = 0;
      return true;
    }
    return false;
  }

  /// Feed one observation; returns true when the path should be reported invalid.
  bool update(bool blocked)
  {
    if (!blocked) {
      count_ = 0;
      return false;
    }
    if (count_ < threshold_) {
      ++count_;
    }
    return count_ >= threshold_;
  }

  void reset() { count_ = 0; }
  int count() const { return count_; }
  int threshold() const { return threshold_; }

private:
  int threshold_;
  int count_{0};
  bool have_key_{false};
  int32_t key_sec_{0};
  uint32_t key_nsec_{0};
  std::size_t key_n_{0};
};

}  // namespace pb_nav2_plugins

#endif  // PB_NAV2_PLUGINS__BT_NODES__PATH_VALIDITY_LOGIC_HPP_
