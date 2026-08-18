// Copyright 2025 Lihan Chen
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

#include "small_gicp_relocalization/small_gicp_relocalization.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "pcl_conversions/pcl_conversions.h"
#include "small_gicp/pcl/pcl_registration.hpp"
#include "small_gicp/util/downsampling_omp.hpp"
#include "small_gicp_relocalization/ground_constraint.hpp"
#include "small_gicp_relocalization/prior_map_transform.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace small_gicp_relocalization
{

SmallGicpRelocalizationNode::SmallGicpRelocalizationNode(const rclcpp::NodeOptions & options)
: Node("small_gicp_relocalization", options),
  result_t_(Eigen::Isometry3d::Identity()),
  previous_result_t_(Eigen::Isometry3d::Identity())
{
  this->declare_parameter("num_threads", 4);
  this->declare_parameter("num_neighbors", 20);
  this->declare_parameter("global_leaf_size", 0.25);
  this->declare_parameter("registered_leaf_size", 0.25);
  this->declare_parameter("max_dist_sq", 1.0);
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("odom_frame", "odom");
  this->declare_parameter("base_frame", "");
  this->declare_parameter("robot_base_frame", "");
  this->declare_parameter("lidar_frame", "");
  this->declare_parameter("prior_pcd_file", "");
  this->declare_parameter("init_pose", std::vector<double>{0., 0., 0., 0., 0., 0.});
  this->declare_parameter("input_cloud_topic", "registered_scan");
  this->declare_parameter("seed_topic", "scpp/map_to_odom_seed");
  this->declare_parameter("min_registration_inliers", 1);
  this->declare_parameter("max_registration_mean_error", 1.0e9);
  this->declare_parameter("max_iterations", 10);
  this->declare_parameter("constrain_to_ground", false);
  this->declare_parameter("map_ground_z", 0.0);
  this->declare_parameter("max_registration_translation_correction", 2.0);
  this->declare_parameter("max_registration_yaw_correction", 0.7853981633974483);
  this->declare_parameter("require_seed_for_initial_alignment", false);
  this->declare_parameter("publish_status", false);
  this->declare_parameter("status_topic", "/localization/reloc_status");
  this->declare_parameter(
    "map_to_prior_pcd", std::vector<double>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});

  this->get_parameter("num_threads", num_threads_);
  this->get_parameter("num_neighbors", num_neighbors_);
  this->get_parameter("global_leaf_size", global_leaf_size_);
  this->get_parameter("registered_leaf_size", registered_leaf_size_);
  this->get_parameter("max_dist_sq", max_dist_sq_);
  this->get_parameter("map_frame", map_frame_);
  this->get_parameter("odom_frame", odom_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("prior_pcd_file", prior_pcd_file_);
  this->get_parameter("init_pose", init_pose_);
  this->get_parameter("input_cloud_topic", input_cloud_topic_);
  this->get_parameter("seed_topic", seed_topic_);
  this->get_parameter("min_registration_inliers", min_registration_inliers_);
  this->get_parameter("max_registration_mean_error", max_registration_mean_error_);
  this->get_parameter("max_iterations", max_iterations_);
  this->get_parameter("constrain_to_ground", constrain_to_ground_);
  this->get_parameter("map_ground_z", map_ground_z_);
  this->get_parameter(
    "max_registration_translation_correction", max_registration_translation_correction_);
  this->get_parameter("max_registration_yaw_correction", max_registration_yaw_correction_);
  this->get_parameter("require_seed_for_initial_alignment", require_seed_for_initial_alignment_);
  this->get_parameter("publish_status", publish_status_);
  this->get_parameter("status_topic", status_topic_);
  map_to_prior_pcd_ = parsePriorMapTransform(
    this->get_parameter("map_to_prior_pcd").as_double_array());

  if (
    min_registration_inliers_ <= 0 || max_iterations_ <= 0 ||
    !std::isfinite(max_registration_mean_error_) || max_registration_mean_error_ <= 0.0 ||
    !std::isfinite(map_ground_z_) ||
    !std::isfinite(max_registration_translation_correction_) ||
    max_registration_translation_correction_ <= 0.0 ||
    !std::isfinite(max_registration_yaw_correction_) || max_registration_yaw_correction_ <= 0.0) {
    throw std::invalid_argument("invalid registration quality parameters");
  }

  // [x, y, z, roll, pitch, yaw] - init_pose parameters
  if (!init_pose_.empty() && init_pose_.size() >= 6) {
    result_t_.translation() << init_pose_[0], init_pose_[1], init_pose_[2];
    result_t_.linear() =
      Eigen::AngleAxisd(init_pose_[5], Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(init_pose_[4], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(init_pose_[3], Eigen::Vector3d::UnitX()).toRotationMatrix();
  }
  previous_result_t_ = result_t_;

  accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  global_map_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  register_ = std::make_shared<small_gicp::Registration<
    small_gicp::GICPFactor, small_gicp::ParallelReductionOMP, small_gicp::RestrictDoFFactor>>();
  if (constrain_to_ground_) {
    register_->general_factor.set_rotation_mask(Eigen::Array3d(0.0, 0.0, 1.0));
    register_->general_factor.set_translation_mask(Eigen::Array3d(1.0, 1.0, 0.0));
  }

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  loadGlobalMap(prior_pcd_file_);

  // Downsample points and convert them into pcl::PointCloud<pcl::PointCovariance>
  target_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *global_map_, global_leaf_size_);

  // Estimate covariances of points
  small_gicp::estimate_covariances_omp(*target_, num_neighbors_, num_threads_);

  // Create KdTree for target
  target_tree_ = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    target_, small_gicp::KdTreeBuilderOMP(num_threads_));

  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    input_cloud_topic_, rclcpp::SensorDataQoS(),
    std::bind(&SmallGicpRelocalizationNode::registeredPcdCallback, this, std::placeholders::_1));

  initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", 10,
    std::bind(&SmallGicpRelocalizationNode::initialPoseCallback, this, std::placeholders::_1));

  seed_sub_ = this->create_subscription<geometry_msgs::msg::TransformStamped>(
    seed_topic_, 10,
    std::bind(&SmallGicpRelocalizationNode::seedCallback, this, std::placeholders::_1));

  if (publish_status_) {
    status_pub_ = this->create_publisher<std_msgs::msg::Bool>(status_topic_, 10);
  }

  register_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500),  // 2 Hz
    std::bind(&SmallGicpRelocalizationNode::performRegistration, this));

  transform_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),  // 20 Hz
    std::bind(&SmallGicpRelocalizationNode::publishTransform, this));
}

void SmallGicpRelocalizationNode::loadGlobalMap(const std::string & file_name)
{
  if (file_name.empty()) {
    throw std::invalid_argument(
      "prior_pcd_file is empty: refusing to start without a prior map");
  }
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(file_name, *global_map_) == -1) {
    throw std::invalid_argument("Couldn't read PCD file: " + file_name);
  }
  transformPriorCloudToMap(*global_map_, map_to_prior_pcd_);
  RCLCPP_INFO(this->get_logger(), "Loaded global map with %zu points", global_map_->points.size());
}

void SmallGicpRelocalizationNode::registeredPcdCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr scan(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::fromROSMsg(*msg, *scan);
  std::lock_guard<std::mutex> lock(state_mutex_);
  last_scan_time_ = msg->header.stamp;
  *accumulated_cloud_ += *scan;
}

void SmallGicpRelocalizationNode::performRegistration()
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr registration_cloud(new pcl::PointCloud<pcl::PointXYZ>());
  Eigen::Isometry3d initial_guess;
  rclcpp::Time registration_scan_time;
  bool enforce_correction_limits = false;
  bool initial_alignment_available = true;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (accumulated_cloud_->empty()) {
      RCLCPP_WARN(this->get_logger(), "No accumulated points to process.");
      return;
    }
    registration_cloud.swap(accumulated_cloud_);
    accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    if (has_accepted_result_) {
      initial_guess = previous_result_t_;
      enforce_correction_limits = true;
    } else if (pending_seed_) {
      initial_guess = *pending_seed_;
      enforce_correction_limits = true;
    } else {
      initial_guess = previous_result_t_;
      initial_alignment_available = !require_seed_for_initial_alignment_;
    }
    registration_scan_time = last_scan_time_;
    pending_seed_.reset();
    pending_seed_stamp_ns_ = 0;
  }
  if (registration_cloud->empty()) {
    RCLCPP_WARN(this->get_logger(), "No accumulated points to process.");
    return;
  }
  if (!initial_alignment_available) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Skipping GICP until an initial seed is available");
    publish_status(false);
    return;
  }

  Eigen::Isometry3d odom_to_base = Eigen::Isometry3d::Identity();
  if (constrain_to_ground_) {
    try {
      const auto transform =
        tf_buffer_->lookupTransform(odom_frame_, robot_base_frame_, registration_scan_time);
      odom_to_base = tf2::transformToEigen(transform.transform);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(
        this->get_logger(), "Skipping grounded GICP: no %s -> %s transform at scan time %.9f: %s",
        odom_frame_.c_str(), robot_base_frame_.c_str(), registration_scan_time.seconds(),
        ex.what());
      return;
    }
    initial_guess = constrainMapToOdomToGround(initial_guess, odom_to_base, map_ground_z_);
  }

  source_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *registration_cloud, registered_leaf_size_);

  small_gicp::estimate_covariances_omp(*source_, num_neighbors_, num_threads_);

  source_tree_ = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    source_, small_gicp::KdTreeBuilderOMP(num_threads_));

  if (!source_ || !source_tree_) {
    return;
  }

  register_->reduction.num_threads = num_threads_;
  register_->rejector.max_dist_sq = max_dist_sq_;
  register_->optimizer.max_iterations = max_iterations_;

  auto result = register_->align(*target_, *source_, *target_tree_, initial_guess);

  const double mean_error = result.num_inliers == 0U
                              ? std::numeric_limits<double>::infinity()
                              : result.error / static_cast<double>(result.num_inliers);
  const bool finite_transform = result.T_target_source.matrix().allFinite();
  double ground_height_error = 0.0;
  double tilt_angle = 0.0;
  bool planar = true;
  if (constrain_to_ground_ && finite_transform) {
    const Eigen::Isometry3d map_to_base = result.T_target_source * odom_to_base;
    ground_height_error = std::abs(map_to_base.translation().z() - map_ground_z_);
    tilt_angle = std::acos(std::clamp(map_to_base.rotation()(2, 2), -1.0, 1.0));
    constexpr double max_ground_height_error = 0.05;
    constexpr double max_tilt_angle = 0.08726646259971647;
    planar = ground_height_error <= max_ground_height_error && tilt_angle <= max_tilt_angle;
  }
  const bool continuous = !enforce_correction_limits || correctionWithinPlanarLimits(
    initial_guess, result.T_target_source, max_registration_translation_correction_,
    max_registration_yaw_correction_);
  const bool accepted = result.num_inliers >= static_cast<std::size_t>(min_registration_inliers_) &&
                         std::isfinite(mean_error) && mean_error <= max_registration_mean_error_ &&
                         finite_transform && planar && continuous;
  if (accepted) {
    const Eigen::Isometry3d accepted_transform =
      constrain_to_ground_
        ? constrainMapToOdomToGround(result.T_target_source, odom_to_base, map_ground_z_)
        : result.T_target_source;
    std::lock_guard<std::mutex> lock(state_mutex_);
    result_t_ = previous_result_t_ = accepted_transform;
    has_accepted_result_ = true;
    publish_status(true);
    RCLCPP_INFO(
      this->get_logger(), "GICP accepted: converged=%d inliers=%zu mean_error=%.6f",
      result.converged, result.num_inliers, mean_error);
  } else {
    RCLCPP_WARN(
      this->get_logger(),
      "GICP rejected: converged=%d inliers=%zu mean_error=%.6f finite=%d planar=%d continuous=%d "
      "ground_error=%.6f tilt=%.6f thresholds=(%d, %.6f)",
      result.converged, result.num_inliers, mean_error, finite_transform, planar, continuous,
      ground_height_error, tilt_angle, min_registration_inliers_, max_registration_mean_error_);
    publish_status(false);
  }
}

void SmallGicpRelocalizationNode::publishTransform()
{
  Eigen::Isometry3d accepted_result;
  rclcpp::Time scan_time;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!has_accepted_result_) {
      return;
    }
    accepted_result = result_t_;
    scan_time = last_scan_time_;
  }

  geometry_msgs::msg::TransformStamped transform_stamped;
  transform_stamped.header.stamp = scan_time;
  transform_stamped.header.frame_id = map_frame_;
  transform_stamped.child_frame_id = odom_frame_;

  const Eigen::Vector3d translation = accepted_result.translation();
  const Eigen::Quaterniond rotation(accepted_result.rotation());

  transform_stamped.transform.translation.x = translation.x();
  transform_stamped.transform.translation.y = translation.y();
  transform_stamped.transform.translation.z = translation.z();
  transform_stamped.transform.rotation.x = rotation.x();
  transform_stamped.transform.rotation.y = rotation.y();
  transform_stamped.transform.rotation.z = rotation.z();
  transform_stamped.transform.rotation.w = rotation.w();

  tf_broadcaster_->sendTransform(transform_stamped);
}

void SmallGicpRelocalizationNode::initialPoseCallback(
  const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  RCLCPP_INFO(
    this->get_logger(), "Received initial pose: [x: %f, y: %f, z: %f]", msg->pose.pose.position.x,
    msg->pose.pose.position.y, msg->pose.pose.position.z);

  Eigen::Isometry3d map_to_robot_base = Eigen::Isometry3d::Identity();
  map_to_robot_base.translation() << msg->pose.pose.position.x, msg->pose.pose.position.y,
    msg->pose.pose.position.z;
  map_to_robot_base.linear() = Eigen::Quaterniond(
                                 msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                                 msg->pose.pose.orientation.y, msg->pose.pose.orientation.z)
                                 .toRotationMatrix();

  if (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_) {
    RCLCPP_WARN(
      this->get_logger(), "Ignoring initial pose in frame %s; expected %s",
      msg->header.frame_id.c_str(), map_frame_.c_str());
    return;
  }

  try {
    auto transform =
      tf_buffer_->lookupTransform(robot_base_frame_, odom_frame_, tf2::TimePointZero);
    Eigen::Isometry3d robot_base_to_odom = tf2::transformToEigen(transform.transform);
    Eigen::Isometry3d map_to_odom = map_to_robot_base * robot_base_to_odom;

    std::lock_guard<std::mutex> lock(state_mutex_);
    pending_seed_ = map_to_odom;
    pending_seed_stamp_ns_ = this->now().nanoseconds();
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN(
      this->get_logger(), "Could not transform initial pose from %s to %s: %s",
      robot_base_frame_.c_str(), odom_frame_.c_str(), ex.what());
  }
}

void SmallGicpRelocalizationNode::publish_status(bool accepted)
{
  if (!status_pub_) {
    return;
  }
  std_msgs::msg::Bool message;
  message.data = accepted;
  status_pub_->publish(message);
}

}  // namespace small_gicp_relocalization

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(small_gicp_relocalization::SmallGicpRelocalizationNode)
