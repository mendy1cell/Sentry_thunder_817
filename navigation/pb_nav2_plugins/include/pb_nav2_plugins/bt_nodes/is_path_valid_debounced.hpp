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

#ifndef PB_NAV2_PLUGINS__BT_NODES__IS_PATH_VALID_DEBOUNCED_HPP_
#define PB_NAV2_PLUGINS__BT_NODES__IS_PATH_VALID_DEBOUNCED_HPP_

#include <chrono>
#include <memory>
#include <string>

#include "behaviortree_cpp/condition_node.h"
#include "nav2_msgs/srv/is_path_valid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pb_nav2_plugins/bt_nodes/path_validity_logic.hpp"
#include "rclcpp/rclcpp.hpp"

namespace pb_nav2_plugins
{

/**
 * @brief Drop-in replacement for nav2's IsPathValid with a debounce.
 *
 * Calls the planner's is_path_valid service on every tick, keeps only the
 * invalid poses within `check_ahead_distance` metres (arc length) ahead of the
 * robot, and returns FAILURE only after `consecutive_failures` blocked ticks in
 * a row. consecutive_failures="1" with a large check_ahead_distance restores the
 * stock behaviour. Service timeout/unavailable returns SUCCESS (no replan) and
 * does not advance the counter.
 */
class IsPathValidDebounced : public BT::ConditionNode
{
public:
  IsPathValidDebounced(const std::string & name, const BT::NodeConfiguration & conf);
  IsPathValidDebounced() = delete;

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("path", "Path to check"),
      BT::InputPort<int>(
        "consecutive_failures", 3, "Blocked ticks in a row before FAILURE (1 = stock behaviour)"),
      BT::InputPort<double>(
        "check_ahead_distance", 3.0, "Only invalid poses within this arc length ahead count [m]"),
      BT::InputPort<std::chrono::milliseconds>("server_timeout", "Service call timeout"),
      BT::InputPort<std::string>("service_name", "is_path_valid", "IsPathValid service name"),
      BT::InputPort<std::string>("robot_frame", "base_link", "Robot frame"),
    };
  }

private:
  void initialize();

  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<nav2_msgs::srv::IsPathValid>::SharedPtr client_;
  std::chrono::milliseconds server_timeout_{20};
  FailureDebouncer debouncer_;
  bool initialized_{false};
};

}  // namespace pb_nav2_plugins

#endif  // PB_NAV2_PLUGINS__BT_NODES__IS_PATH_VALID_DEBOUNCED_HPP_
