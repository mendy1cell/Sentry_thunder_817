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

#include "pb_nav2_plugins/bt_nodes/is_path_valid_debounced.hpp"

#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"

namespace pb_nav2_plugins
{

IsPathValidDebounced::IsPathValidDebounced(
  const std::string & name, const BT::NodeConfiguration & conf)
: BT::ConditionNode(name, conf)
{
}

void IsPathValidDebounced::initialize()
{
  node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");

  std::string service_name = "is_path_valid";
  getInput("service_name", service_name);
  client_ = node_->create_client<nav2_msgs::srv::IsPathValid>(service_name);

  // Same default source as nav2's IsPathValid: the blackboard value, overridable by the port.
  server_timeout_ = config().blackboard->template get<std::chrono::milliseconds>("server_timeout");
  std::chrono::milliseconds port_timeout;
  if (getInput("server_timeout", port_timeout)) {
    server_timeout_ = port_timeout;
  }

  int n = 3;
  getInput("consecutive_failures", n);
  debouncer_ = FailureDebouncer(n);
  initialized_ = true;
}

BT::NodeStatus IsPathValidDebounced::tick()
{
  if (!initialized_) {
    initialize();
  }

  nav_msgs::msg::Path path;
  getInput("path", path);
  if (path.poses.empty()) {
    // Nothing to validate: same as stock (service reports invalid) -> request a replan.
    debouncer_.reset();
    return BT::NodeStatus::FAILURE;
  }
  debouncer_.observePath(path.header.stamp.sec, path.header.stamp.nanosec, path.poses.size());

  auto request = std::make_shared<nav2_msgs::srv::IsPathValid::Request>();
  request->path = path;
  auto result = client_->async_send_request(request);
  if (
    rclcpp::spin_until_future_complete(node_, result, server_timeout_) !=
    rclcpp::FutureReturnCode::SUCCESS) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 5000,
      "IsPathValidDebounced: is_path_valid service timed out or unavailable, assuming valid");
    return BT::NodeStatus::SUCCESS;
  }
  const auto response = result.get();

  bool blocked = false;
  if (!response->is_valid) {
    double ahead = 3.0;
    getInput("check_ahead_distance", ahead);
    std::string robot_frame = "base_link";
    getInput("robot_frame", robot_frame);
    const std::string path_frame = path.header.frame_id.empty() ? "map" : path.header.frame_id;
    try {
      auto tf_buffer = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
      const auto tf = tf_buffer->lookupTransform(path_frame, robot_frame, tf2::TimePointZero);
      const std::vector<int64_t> invalid(
        response->invalid_pose_indices.begin(), response->invalid_pose_indices.end());
      if (invalid.empty()) {
        blocked = true;  // invalid without indices: cannot localise it, trust the service
      } else {
        blocked =
          countBlockingAhead(
            path.poses, tf.transform.translation.x, tf.transform.translation.y, invalid, ahead) > 0;
      }
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 5000,
        "IsPathValidDebounced: TF %s->%s failed (%s), assuming valid", path_frame.c_str(),
        robot_frame.c_str(), ex.what());
      return BT::NodeStatus::SUCCESS;
    }
  }

  return debouncer_.update(blocked) ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
}

}  // namespace pb_nav2_plugins

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<pb_nav2_plugins::IsPathValidDebounced>("IsPathValidDebounced");
}
