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

#include "pb_nav2_plugins/bt_nodes/is_trajectory_still_good.hpp"

#include <cmath>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"

namespace pb_nav2_plugins
{

IsTrajectoryStillGood::IsTrajectoryStillGood(
  const std::string & name, const BT::NodeConfiguration & conf)
: BT::ConditionNode(name, conf)
{
  node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");

  std::string traj_topic = "smoother_server/minco_polynomial_trajectory";
  std::string costmap_topic = "local_costmap/costmap_raw";
  getInput("trajectory_topic", traj_topic);
  getInput("costmap_topic", costmap_topic);

  callback_group_ =
    node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  callback_group_executor_.add_callback_group(callback_group_, node_->get_node_base_interface());
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = callback_group_;

  traj_sub_ = node_->create_subscription<interfaces::msg::MincoTrajectory>(
    traj_topic, rclcpp::QoS(10),
    std::bind(&IsTrajectoryStillGood::trajectoryCallback, this, std::placeholders::_1),
    sub_options);
  costmap_sub_ = node_->create_subscription<nav2_msgs::msg::Costmap>(
    costmap_topic, rclcpp::SensorDataQoS(),
    std::bind(&IsTrajectoryStillGood::costmapCallback, this, std::placeholders::_1), sub_options);

  callback_group_executor_thread_ = std::thread([this]() { callback_group_executor_.spin(); });
}

IsTrajectoryStillGood::~IsTrajectoryStillGood()
{
  callback_group_executor_.cancel();
  if (callback_group_executor_thread_.joinable()) {
    callback_group_executor_thread_.join();
  }
}

void IsTrajectoryStillGood::trajectoryCallback(interfaces::msg::MincoTrajectory::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  latest_traj_ = msg;
}

void IsTrajectoryStillGood::costmapCallback(nav2_msgs::msg::Costmap::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  latest_costmap_ = msg;
}

BT::NodeStatus IsTrajectoryStillGood::tick()
{
  TrajectoryCheckInput in;
  getInput("enabled", in.enabled);
  getInput("max_age", in.max_age);
  getInput("min_remaining", in.min_remaining);
  double horizon = 4.0;
  getInput("check_horizon", horizon);
  int lethal = 253;
  getInput("lethal_cost", lethal);

  nav_msgs::msg::Path path;
  getInput("global_path", path);

  interfaces::msg::MincoTrajectory::SharedPtr traj_msg;
  nav2_msgs::msg::Costmap::SharedPtr costmap;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    traj_msg = latest_traj_;
    costmap = latest_costmap_;
  }

  PolyTrajectory traj;
  if (traj_msg) {
    traj.start_time = rclcpp::Time(traj_msg->start_time).seconds();
    traj.durations = traj_msg->durations;
    traj.coeffs = traj_msg->coefficients;
  }
  in.have_trajectory = traj_msg && traj.valid();

  in.path_changed = !have_recorded_path_ || rec_sec_ != path.header.stamp.sec ||
                    rec_nanosec_ != path.header.stamp.nanosec || rec_size_ != path.poses.size();

  if (in.have_trajectory) {
    const double now = node_->now().seconds();
    const double total = traj.totalDuration();
    in.age = now - traj.start_time;
    in.remaining = traj.start_time + total - now;

    if (!path.poses.empty()) {
      double ex, ey;
      traj.position(total, ex, ey);
      const auto & g = path.poses.back().pose.position;
      in.traj_ends_at_path_end = std::hypot(ex - g.x, ey - g.y) <= 0.2;
    }

    if (costmap) {
      // Trajectory is expressed in traj_msg->header.frame_id, the costmap in its own frame.
      double yaw = 0.0, tx = 0.0, ty = 0.0;
      bool usable = true;
      const std::string & tf = traj_msg->header.frame_id;
      const std::string & cf = costmap->header.frame_id;
      if (!tf.empty() && !cf.empty() && tf != cf) {
        try {
          auto buf = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
          const auto t = buf->lookupTransform(cf, tf, tf2::TimePointZero);
          const auto & q = t.transform.rotation;
          yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
          tx = t.transform.translation.x;
          ty = t.transform.translation.y;
        } catch (const tf2::TransformException & ex) {
          usable = false;
          RCLCPP_WARN_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 5000,
            "IsTrajectoryStillGood: TF %s->%s failed (%s), skipping collision check", tf.c_str(),
            cf.c_str(), ex.what());
        }
      }
      if (usable) {
        CostGridView grid;
        grid.origin_x = costmap->metadata.origin.position.x;
        grid.origin_y = costmap->metadata.origin.position.y;
        grid.resolution = costmap->metadata.resolution;
        grid.size_x = costmap->metadata.size_x;
        grid.size_y = costmap->metadata.size_y;
        grid.data = costmap->data.size() >= static_cast<std::size_t>(grid.size_x) * grid.size_y
                      ? costmap->data.data()
                      : nullptr;
        in.collision_ahead = trajectoryHitsLethal(
          traj, grid, now - traj.start_time, horizon, lethal, 0.05, yaw, tx, ty);
      }
    }
  }

  const ResolveReason reason = decideResolve(in);
  if (reason == ResolveReason::None) {
    return BT::NodeStatus::SUCCESS;
  }

  have_recorded_path_ = true;
  rec_sec_ = path.header.stamp.sec;
  rec_nanosec_ = path.header.stamp.nanosec;
  rec_size_ = path.poses.size();
  return BT::NodeStatus::FAILURE;
}

}  // namespace pb_nav2_plugins

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<pb_nav2_plugins::IsTrajectoryStillGood>("IsTrajectoryStillGood");
}
