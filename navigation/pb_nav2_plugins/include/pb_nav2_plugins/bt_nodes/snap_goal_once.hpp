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

#ifndef PB_NAV2_PLUGINS__BT_NODES__SNAP_GOAL_ONCE_HPP_
#define PB_NAV2_PLUGINS__BT_NODES__SNAP_GOAL_ONCE_HPP_

#include <chrono>
#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "pb_nav2_plugins/bt_nodes/goal_snap_logic.hpp"
#include "rclcpp/rclcpp.hpp"

namespace pb_nav2_plugins
{

/**
 * @brief Snaps a goal sitting in an inflated/lethal cell to the nearest
 *        acceptable cell, once per goal (global costmap fetched on demand via GetCostmap), then re-emits the cached result.
 *
 * Without this, the planner's tolerance moves the end point on every replan
 * while the goal cell flickers between unknown and lethal. enabled=false makes
 * the node a pure pass-through. Always returns SUCCESS.
 */
class SnapGoalOnce : public BT::SyncActionNode
{
public:
  SnapGoalOnce(const std::string & name, const BT::NodeConfiguration & conf);
  SnapGoalOnce() = delete;
  ~SnapGoalOnce() override = default;

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Original goal"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("output_goal", "Snapped goal"),
      BT::InputPort<bool>("enabled", true, "false = pass the goal through unchanged"),
      BT::InputPort<double>("search_radius", 0.5, "Search radius around the goal [m]"),
      BT::InputPort<int>("max_cost", 128, "Cells with cost >= this are not acceptable (255 ok)"),
      BT::InputPort<std::string>(
        "costmap_service", "global_costmap/get_costmap",
        "nav2_msgs/GetCostmap service of the global costmap (fetched once per new goal)"),
      BT::InputPort<double>("service_timeout", 0.5, "Service call timeout [s]"),
    };
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<nav2_msgs::srv::GetCostmap>::SharedPtr client_;
  std::string client_service_name_;

  bool have_cache_{false};
  geometry_msgs::msg::PoseStamped cached_input_;
  geometry_msgs::msg::PoseStamped cached_output_;
};

}  // namespace pb_nav2_plugins

#endif  // PB_NAV2_PLUGINS__BT_NODES__SNAP_GOAL_ONCE_HPP_
