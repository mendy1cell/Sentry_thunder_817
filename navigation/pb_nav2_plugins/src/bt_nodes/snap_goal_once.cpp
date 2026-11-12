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

#include "pb_nav2_plugins/bt_nodes/snap_goal_once.hpp"

#include <chrono>
#include <cmath>
#include <string>

#include "pb_nav2_plugins/bt_nodes/costmap_conversion.hpp"

namespace pb_nav2_plugins
{

SnapGoalOnce::SnapGoalOnce(const std::string & name, const BT::NodeConfiguration & conf)
: BT::SyncActionNode(name, conf)
{
  node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
}

BT::NodeStatus SnapGoalOnce::tick()
{
  geometry_msgs::msg::PoseStamped goal;
  if (!getInput("goal", goal)) {
    return BT::NodeStatus::FAILURE;
  }

  bool enabled = true;
  getInput("enabled", enabled);
  if (!enabled) {
    have_cache_ = false;
    setOutput("output_goal", goal);
    return BT::NodeStatus::SUCCESS;
  }

  if (have_cache_) {
    const double d = std::hypot(
      goal.pose.position.x - cached_input_.pose.position.x,
      goal.pose.position.y - cached_input_.pose.position.y);
    if (d <= 0.01 && goal.header.stamp == cached_input_.header.stamp) {
      setOutput("output_goal", cached_output_);
      return BT::NodeStatus::SUCCESS;
    }
  }

  std::string service_name = "global_costmap/get_costmap";
  getInput("costmap_service", service_name);
  double timeout_s = 0.5;
  getInput("service_timeout", timeout_s);
  if (!client_ || client_service_name_ != service_name) {
    client_ = node_->create_client<nav2_msgs::srv::GetCostmap>(service_name);
    client_service_name_ = service_name;
  }

  auto request = std::make_shared<nav2_msgs::srv::GetCostmap::Request>();
  auto future = client_->async_send_request(request);
  if (
    rclcpp::spin_until_future_complete(
      node_, future,
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(timeout_s))) != rclcpp::FutureReturnCode::SUCCESS) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 5000,
      "SnapGoalOnce: %s timed out or unavailable, passing the goal through", service_name.c_str());
    client_->remove_pending_request(future);
    setOutput("output_goal", goal);  // not cached: retry on the next tick
    return BT::NodeStatus::SUCCESS;
  }
  const auto cm = future.get();
  if (!goal.header.frame_id.empty() && goal.header.frame_id != cm->map.header.frame_id) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 5000,
      "SnapGoalOnce: goal frame '%s' != costmap frame '%s', passing the goal through",
      goal.header.frame_id.c_str(), cm->map.header.frame_id.c_str());
    setOutput("output_goal", goal);
    return BT::NodeStatus::SUCCESS;
  }

  double radius = 0.5;
  int max_cost = 128;
  getInput("search_radius", radius);
  getInput("max_cost", max_cost);

  const CostGrid grid = costmapMsgToGrid(cm->map);

  const SnapResult r = snapGoal(grid, goal.pose.position.x, goal.pose.position.y, radius, max_cost);
  geometry_msgs::msg::PoseStamped out = goal;
  if (r.snapped) {
    out.pose.position.x = r.x;
    out.pose.position.y = r.y;
    RCLCPP_INFO(
      node_->get_logger(), "SnapGoalOnce: goal (%.2f, %.2f) -> (%.2f, %.2f)", goal.pose.position.x,
      goal.pose.position.y, r.x, r.y);
  }
  cached_input_ = goal;
  cached_output_ = out;
  have_cache_ = true;
  setOutput("output_goal", out);
  return BT::NodeStatus::SUCCESS;
}

}  // namespace pb_nav2_plugins

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<pb_nav2_plugins::SnapGoalOnce>("SnapGoalOnce");
}
