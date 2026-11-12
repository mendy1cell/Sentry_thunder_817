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

#ifndef PB_NAV2_PLUGINS__BT_NODES__IS_TRAJECTORY_STILL_GOOD_HPP_
#define PB_NAV2_PLUGINS__BT_NODES__IS_TRAJECTORY_STILL_GOOD_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "behaviortree_cpp/condition_node.h"
#include "interfaces/msg/minco_trajectory.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pb_nav2_plugins/bt_nodes/trajectory_check_logic.hpp"
#include "rclcpp/rclcpp.hpp"

namespace pb_nav2_plugins
{

/**
 * @brief SUCCESS = the current MINCO trajectory can be kept; FAILURE = re-solve.
 *
 * Meant as the first child of a Fallback in front of TruncatePathLocal+SmoothPath.
 * FAILURE when: no trajectory yet; global_path changed since the last FAILURE
 * (stamp or size); trajectory older than max_age; less than min_remaining
 * seconds left and it does not end at the global path end; or the trajectory
 * within check_horizon touches a local-costmap cell >= lethal_cost.
 * enabled=false always returns FAILURE (old behaviour: re-solve every tick).
 */
class IsTrajectoryStillGood : public BT::ConditionNode
{
public:
  IsTrajectoryStillGood(const std::string & name, const BT::NodeConfiguration & conf);
  IsTrajectoryStillGood() = delete;
  ~IsTrajectoryStillGood() override;

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("global_path", "Global path from the planner"),
      BT::InputPort<double>("check_horizon", 4.0, "Collision look-ahead [s]"),
      BT::InputPort<double>("max_age", 1.0, "Max trajectory age before a re-solve [s]"),
      BT::InputPort<double>("min_remaining", 3.0, "Min remaining duration unless at path end [s]"),
      BT::InputPort<int>("lethal_cost", 253, "Cost >= this counts as collision (255 unknown=safe)"),
      BT::InputPort<bool>("enabled", true, "false = always FAILURE (re-solve every tick)"),
      BT::InputPort<std::string>(
        "trajectory_topic", "smoother_server/minco_polynomial_trajectory",
        "MINCO trajectory topic"),
      BT::InputPort<std::string>(
        "costmap_topic", "local_costmap/costmap_raw", "Local costmap (raw) topic"),
    };
  }

private:
  void trajectoryCallback(interfaces::msg::MincoTrajectory::SharedPtr msg);
  void costmapCallback(nav2_msgs::msg::Costmap::SharedPtr msg);

  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_group_executor_;
  std::thread callback_group_executor_thread_;
  rclcpp::Subscription<interfaces::msg::MincoTrajectory>::SharedPtr traj_sub_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr costmap_sub_;

  std::mutex mutex_;
  interfaces::msg::MincoTrajectory::SharedPtr latest_traj_;
  nav2_msgs::msg::Costmap::SharedPtr latest_costmap_;

  // Global path recorded at the last FAILURE (only touched from tick()).
  bool have_recorded_path_{false};
  int32_t rec_sec_{0};
  uint32_t rec_nanosec_{0};
  std::size_t rec_size_{0};
};

}  // namespace pb_nav2_plugins

#endif  // PB_NAV2_PLUGINS__BT_NODES__IS_TRAJECTORY_STILL_GOOD_HPP_
