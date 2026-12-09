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
// Modified 2026 Thunder Team

#include "small_gicp_relocalization/small_gicp_relocalization.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <utility>

#include "pcl_conversions/pcl_conversions.h"
#include "small_gicp/pcl/pcl_registration.hpp"
#include "small_gicp/util/downsampling_omp.hpp"
#include "small_gicp_relocalization/component_params.hpp"
#include "small_gicp_relocalization/ground_constraint.hpp"
#include "small_gicp_relocalization/ground_planarity.hpp"
#include "small_gicp_relocalization/initial_guess.hpp"
#include "small_gicp_relocalization/prior_map_transform.hpp"
#include "small_gicp_relocalization/scan_context.hpp"
#include "small_gicp_relocalization/spawn_prior.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace small_gicp_relocalization
{

namespace
{

// Prior sigma of map->odom when the self map mode starts: the map frame IS the
// LIO odom frame at the start (or the configured init_pose / spawn pose), so
// the pose is known by definition and tracking never observes it again.
constexpr double kSelfMapStartSigmaXy = 0.05;   // [m]
constexpr double kSelfMapStartSigmaYaw = 0.02;  // [rad]
constexpr double kRadToDeg = 57.29577951308232;

}  // namespace

SmallGicpRelocalizationNode::SmallGicpRelocalizationNode(const rclcpp::NodeOptions & options)
: Node("small_gicp_relocalization", options),
  result_t_(Eigen::Isometry3d::Identity())
{
  this->declare_parameter("num_threads", 4);
  this->declare_parameter("num_neighbors", 20);
  this->declare_parameter("global_leaf_size", 0.25);
  this->declare_parameter("registered_leaf_size", 0.25);
  this->declare_parameter("max_dist_sq", 1.0);
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("odom_frame", "odom");
  this->declare_parameter("robot_base_frame", "");
  this->declare_parameter("prior_pcd_file", "");
  // Directory written by build_map_bundle. Empty: no global relocalization.
  // prior_pcd_file stays the registration target; both must be in the same map
  // frame (an empty prior_pcd_file falls back to the bundle's map.pcd).
  this->declare_parameter("map_bundle", "");
  this->declare_parameter("init_pose", std::vector<double>{0., 0., 0., 0., 0., 0.});
  this->declare_parameter("input_cloud_topic", "registered_scan");
  this->declare_parameter("seed_topic", "/localization/map_to_odom_seed");
  this->declare_parameter("odometry_topic", "/localization/odometry");
  this->declare_parameter("reloc_jump_topic", "/localization/reloc_jump");
  this->declare_parameter("max_tracking_step_translation", 0.25);
  this->declare_parameter("max_tracking_step_yaw", 0.20);
  this->declare_parameter("tracking_jump_confirm_count", 2);
  this->declare_parameter("jump_event_translation_thresh", 0.15);
  this->declare_parameter("jump_event_yaw_thresh", 0.15);
  this->declare_parameter("min_registration_inliers", 1);
  this->declare_parameter("max_registration_mean_error", 1.0e9);
  this->declare_parameter("max_iterations", 10);
  this->declare_parameter("constrain_to_ground", false);
  this->declare_parameter("map_ground_z", 0.0);
  this->declare_parameter("max_registration_translation_correction", 2.0);
  this->declare_parameter("max_registration_yaw_correction", 0.7853981633974483);
  this->declare_parameter("require_seed_for_initial_alignment", false);
  // A pending seed is retried for this many registration attempts (accepted
  // ends it immediately), then dropped.
  this->declare_parameter("seed_max_attempts", 5);
  // Planarity gates applied to the registered map->base pose when
  // constrain_to_ground is true.
  this->declare_parameter("max_ground_height_error", 0.05);
  this->declare_parameter("max_ground_tilt_rad", 0.08726646259971647);
  // Spawn point prior in the map frame, [x, y, yaw]. When enabled and no
  // result has been accepted yet it becomes the initial pending seed.
  // TODO: fill measured coordinates (placeholders are zeros).
  this->declare_parameter("spawn_prior.enabled", false);
  this->declare_parameter("spawn_prior.side", "red");
  this->declare_parameter("spawn_prior.red", std::vector<double>{0.0, 0.0, 0.0});
  this->declare_parameter("spawn_prior.blue", std::vector<double>{0.0, 0.0, 0.0});
  this->declare_parameter("publish_status", false);
  this->declare_parameter("status_topic", "/localization/reloc_status");
  // std_msgs/Bool (transient_local): true while the pose is trusted (NORMAL or
  // OBS_DEGRADED). std_msgs/String: "<STATE>: <reason>". Both on change and at
  // 1 Hz.
  this->declare_parameter("pose_trusted_topic", "/localization/pose_trusted");
  this->declare_parameter("state_topic", "/localization/state");
  this->declare_parameter(
    "map_to_prior_pcd", std::vector<double>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});

  this->get_parameter("num_threads", num_threads_);
  this->get_parameter("num_neighbors", num_neighbors_);
  this->get_parameter("global_leaf_size", global_leaf_size_);
  this->get_parameter("registered_leaf_size", registered_leaf_size_);
  this->get_parameter("max_dist_sq", max_dist_sq_);
  this->get_parameter("map_frame", map_frame_);
  this->get_parameter("odom_frame", odom_frame_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("prior_pcd_file", prior_pcd_file_);
  this->get_parameter("map_bundle", map_bundle_dir_);
  this->get_parameter("init_pose", init_pose_);
  this->get_parameter("input_cloud_topic", input_cloud_topic_);
  this->get_parameter("seed_topic", seed_topic_);
  this->get_parameter("odometry_topic", odometry_topic_);
  this->get_parameter("reloc_jump_topic", reloc_jump_topic_);
  this->get_parameter("max_tracking_step_translation", max_tracking_step_translation_);
  this->get_parameter("max_tracking_step_yaw", max_tracking_step_yaw_);
  this->get_parameter("tracking_jump_confirm_count", tracking_jump_confirm_count_);
  this->get_parameter("jump_event_translation_thresh", jump_event_translation_thresh_);
  this->get_parameter("jump_event_yaw_thresh", jump_event_yaw_thresh_);
  this->get_parameter("min_registration_inliers", min_registration_inliers_);
  this->get_parameter("max_registration_mean_error", max_registration_mean_error_);
  this->get_parameter("max_iterations", max_iterations_);
  this->get_parameter("constrain_to_ground", constrain_to_ground_);
  this->get_parameter("map_ground_z", map_ground_z_);
  this->get_parameter(
    "max_registration_translation_correction", max_registration_translation_correction_);
  this->get_parameter("max_registration_yaw_correction", max_registration_yaw_correction_);
  this->get_parameter("require_seed_for_initial_alignment", require_seed_for_initial_alignment_);
  this->get_parameter("seed_max_attempts", seed_max_attempts_);
  this->get_parameter("max_ground_height_error", max_ground_height_error_);
  this->get_parameter("max_ground_tilt_rad", max_ground_tilt_rad_);
  this->get_parameter("spawn_prior.enabled", spawn_prior_enabled_);
  this->get_parameter("publish_status", publish_status_);
  this->get_parameter("status_topic", status_topic_);
  this->get_parameter("pose_trusted_topic", pose_trusted_topic_);
  this->get_parameter("state_topic", state_topic_);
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
  if (
    seed_max_attempts_ <= 0 || !std::isfinite(max_ground_height_error_) ||
    max_ground_height_error_ <= 0.0 || !std::isfinite(max_ground_tilt_rad_) ||
    max_ground_tilt_rad_ <= 0.0)
  {
    throw std::invalid_argument("invalid seed / ground planarity parameters");
  }
  if (pose_trusted_topic_.empty() || state_topic_.empty()) {
    throw std::invalid_argument("pose_trusted_topic and state_topic must not be empty");
  }
  if (
    !std::isfinite(max_tracking_step_translation_) || max_tracking_step_translation_ <= 0.0 ||
    !std::isfinite(max_tracking_step_yaw_) || max_tracking_step_yaw_ <= 0.0 ||
    tracking_jump_confirm_count_ < 1 ||
    !std::isfinite(jump_event_translation_thresh_) || jump_event_translation_thresh_ <= 0.0 ||
    !std::isfinite(jump_event_yaw_thresh_) || jump_event_yaw_thresh_ <= 0.0)
  {
    throw std::invalid_argument("invalid tracking jump suppression / jump event parameters");
  }
  // Each declares its prefixed parameters and throws std::invalid_argument on
  // invalid values.
  observability_params_ = declareObservabilityParams(*this);
  MapOdomEstimatorParams est_params = declareEstimatorParams(*this);
  est_params.max_tracking_step_translation_m = max_tracking_step_translation_;
  est_params.max_tracking_step_yaw_rad = max_tracking_step_yaw_;
  est_params.tracking_jump_confirm_count = tracking_jump_confirm_count_;
  estimator_ = MapOdomEstimator(est_params);
  state_machine_ = LocalizationStateMachine(declareStateMachineParams(*this));
  const LioHealthParams lio_health_params = declareLioHealthParams(*this);
  time_backwards_tolerance_ns_ =
    static_cast<std::int64_t>(std::llround(lio_health_params.time_backwards_tolerance_s * 1e9));
  lio_health_ = LioHealth(lio_health_params);
  global_params_ = declareGlobalRelocParams(*this);
  if (global_params_.max_accept_mean_error > max_registration_mean_error_) {
    RCLCPP_WARN(
      this->get_logger(),
      "global_reloc.max_accept_mean_error (%.4f) exceeds max_registration_mean_error (%.4f): "
      "global acceptance is meant to be stricter than tracking, so the effective limit of a "
      "search is max_registration_mean_error. Calibrate it per map (about 1.4x the steady "
      "state tracking mean error).",
      global_params_.max_accept_mean_error, max_registration_mean_error_);
  }
  self_map_params_ = declareSelfMapParams(*this);
  self_map_enabled_ = self_map_params_.enabled;
  self_map_params_.builder.ground_z = map_ground_z_;
  trusted_base_lag_ = static_cast<std::size_t>(lio_health_params.velocity_confirm_samples);
  // Without a base frame there is no odom->base_link to watch.
  lio_health_enabled_ = !robot_base_frame_.empty();
  if (self_map_enabled_) {
    // The self map is the only map: a prior map would be a second, conflicting
    // definition of the map frame.
    if (!prior_pcd_file_.empty() || !map_bundle_dir_.empty()) {
      throw std::invalid_argument(
        "self_map.enabled excludes a prior map: the self map builds its own map in the LIO odom "
        "frame of the start. Unset prior_pcd_file and map_bundle (or disable self_map.enabled)");
    }
    if (robot_base_frame_.empty()) {
      throw std::invalid_argument(
        "self_map.enabled needs robot_base_frame: the map frame starts at odom->base_link and "
        "the self map is built from the base pose");
    }
    try {
      self_map_builder_ = std::make_unique<SelfMapBuilder>(self_map_params_.builder);
    } catch (const std::exception & ex) {
      throw std::invalid_argument(std::string("invalid self_map parameters: ") + ex.what());
    }
  }
  if (!map_bundle_dir_.empty()) {
    if (robot_base_frame_.empty()) {
      throw std::invalid_argument(
        "map_bundle needs robot_base_frame: the global search builds the query scan in the "
        "base frame and starts from odom->base_link");
    }
    try {
      bundle_ = std::make_shared<const MapBundle>(loadMapBundle(map_bundle_dir_));
    } catch (const std::exception & ex) {
      throw std::invalid_argument(
        "map_bundle '" + map_bundle_dir_ + "' is invalid: " + ex.what());
    }
    global_enabled_ = true;
    global_machinery_ = true;
    // Descriptor heights are above the bundle floor, the query is built relative to base_link
    // (which sits at map_ground_z): raise it by the height of base_link above the floor.
    query_height_offset_ = baseHeightAboveGround(map_ground_z_, bundle_->ground_z);
    if (query_height_offset_ < -0.05 || query_height_offset_ > 0.5) {
      RCLCPP_WARN(
        this->get_logger(),
        "map_bundle ground_z (%.3f) and map_ground_z (%.3f) put base_link %.3f m above the "
        "bundle floor; query heights are raised by that amount. Check map_ground_z and that the "
        "bundle was built from this map", bundle_->ground_z, map_ground_z_, query_height_offset_);
    } else {
      RCLCPP_INFO(
        this->get_logger(),
        "map_bundle floor at z=%.3f, map_ground_z=%.3f: base_link is %.3f m above the floor "
        "(added to the query heights)", bundle_->ground_z, map_ground_z_, query_height_offset_);
    }
    if (!map_to_prior_pcd_.isApprox(Eigen::Isometry3d::Identity())) {
      RCLCPP_WARN(
        this->get_logger(),
        "map_to_prior_pcd is not the identity: the map_bundle must have been built from the "
        "cloud in the map frame, otherwise its candidates do not match the registration target");
    }
    RCLCPP_INFO(
      this->get_logger(), "Loaded map bundle '%s': %zu keyframes x %d descriptors, %d x %d",
      map_bundle_dir_.c_str(), bundle_->keyframes.size(), bundle_->augment_count,
      bundle_->params.num_rings, bundle_->params.num_sectors);
  }
  state_reason_ = self_map_enabled_ ? "waiting for the first odom->base_link sample" :
    "waiting for first alignment";
  if (spawn_prior_enabled_) {
    // Throws std::invalid_argument on a bad side or malformed coordinates.
    spawn_prior_map_to_base_ = spawnPriorMapToBase(
      this->get_parameter("spawn_prior.side").as_string(),
      this->get_parameter("spawn_prior.red").as_double_array(),
      this->get_parameter("spawn_prior.blue").as_double_array(), map_ground_z_);
  }

  // [x, y, z, roll, pitch, yaw] - init_pose parameters
  if (!init_pose_.empty() && init_pose_.size() >= 6) {
    result_t_.translation() << init_pose_[0], init_pose_[1], init_pose_[2];
    result_t_.linear() =
      Eigen::AngleAxisd(init_pose_[5], Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(init_pose_[4], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(init_pose_[3], Eigen::Vector3d::UnitX()).toRotationMatrix();
  }
  init_pose_t_ = result_t_;

  accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  global_map_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  register_ = makeRegistration();

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  if (self_map_enabled_) {
    // No target yet: the first snapshot with a keyframe installs it.
    query_height_offset_ = baseHeightAboveGround(map_ground_z_, self_map_params_.builder.ground_z);
    global_machinery_ = true;
    RCLCPP_INFO(
      this->get_logger(),
      "Self map mode: no prior map. The map frame starts as the LIO odom frame (map->odom = %s, "
      "base_link on the ground at z=%.3f); tracking registration is OFF (a map built by the same "
      "LIO session cannot correct its drift). Scans of trusted NORMAL time build a self map "
      "(keyframe every %.1f m / %.0f deg, rebuilt every %.1f s) for the LIO restart recovery "
      "seed and global searches (from %d keyframes)",
      spawn_prior_enabled_ ? "the spawn prior pose" : "init_pose", map_ground_z_,
      self_map_params_.builder.keyframe_distance_m,
      self_map_params_.builder.keyframe_yaw_rad * kRadToDeg,
      self_map_params_.refresh_period_s, self_map_params_.min_keyframes_for_search);
  } else {
    loadGlobalMap(prior_pcd_file_);
    // Downsample, covariances, KdTree (the same function rebuilds the self map).
    target_ = buildGicpTarget(*global_map_, global_leaf_size_, num_neighbors_, num_threads_);
    if (!target_) {
      throw std::invalid_argument(
        "the prior map has too few usable points for the registration target: " +
        prior_pcd_file_);
    }
  }

  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    input_cloud_topic_, rclcpp::SensorDataQoS(),
    std::bind(&SmallGicpRelocalizationNode::registeredPcdCallback, this, std::placeholders::_1));

  initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", 10,
    std::bind(&SmallGicpRelocalizationNode::initialPoseCallback, this, std::placeholders::_1));

  seed_sub_ = this->create_subscription<geometry_msgs::msg::TransformStamped>(
    seed_topic_, 10,
    std::bind(&SmallGicpRelocalizationNode::seedCallback, this, std::placeholders::_1));

  if (!odometry_topic_.empty()) {
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odometry_topic_, rclcpp::SensorDataQoS(),
      std::bind(&SmallGicpRelocalizationNode::odometryCallback, this, std::placeholders::_1));
  }

  if (publish_status_) {
    status_pub_ = this->create_publisher<std_msgs::msg::Bool>(status_topic_, 10);
  }
  pose_trusted_pub_ = this->create_publisher<std_msgs::msg::Bool>(
    pose_trusted_topic_, rclcpp::QoS(1).reliable().transient_local());
  state_pub_ = this->create_publisher<std_msgs::msg::String>(state_topic_, 10);
  if (!reloc_jump_topic_.empty()) {
    reloc_jump_pub_ = this->create_publisher<thunder_interfaces::msg::RelocJumpEvent>(
      reloc_jump_topic_, rclcpp::QoS(10).reliable().durability_volatile());
  }

  register_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500),  // 2 Hz
    std::bind(&SmallGicpRelocalizationNode::performRegistration, this));

  transform_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),  // 20 Hz
    std::bind(&SmallGicpRelocalizationNode::publishTransform, this));

  status_timer_ = this->create_wall_timer(
    std::chrono::seconds(1),
    std::bind(&SmallGicpRelocalizationNode::publishStatusTopics, this));

  // Forces a global search from any state (no-op answer without a map_bundle).
  relocalize_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "~/relocalize",
    std::bind(
      &SmallGicpRelocalizationNode::relocalizeService, this, std::placeholders::_1,
      std::placeholders::_2));
  if (global_machinery_) {
    global_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&SmallGicpRelocalizationNode::globalRelocTick, this));
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    publishPoseTrusted(true);
    publishState();
  }
  if (global_machinery_) {
    // The searches run on a worker thread: the executor (single threaded when
    // the node is run as a component) only hands jobs over and applies results.
    // Started last so that a throwing constructor never leaves a thread behind.
    global_thread_ = std::thread(&SmallGicpRelocalizationNode::globalWorkerLoop, this);
  }
  if (self_map_enabled_) {
    // Rebuilds the target and bundle from the snapshots (single flight).
    self_map_thread_ = std::thread(&SmallGicpRelocalizationNode::selfMapWorkerLoop, this);
  }
}

SmallGicpRelocalizationNode::~SmallGicpRelocalizationNode()
{
  {
    std::lock_guard<std::mutex> lock(global_mutex_);
    global_stop_ = true;
  }
  global_cv_.notify_all();
  if (global_thread_.joinable()) {
    global_thread_.join();
  }
  {
    std::lock_guard<std::mutex> lock(self_map_mutex_);
    self_map_stop_ = true;
  }
  self_map_cv_.notify_all();
  if (self_map_thread_.joinable()) {
    self_map_thread_.join();
  }
}

std::unique_ptr<SmallGicpRelocalizationNode::GicpRegistration>
SmallGicpRelocalizationNode::makeRegistration() const
{
  auto registration = std::make_unique<GicpRegistration>();
  if (constrain_to_ground_) {
    registration->general_factor.set_rotation_mask(Eigen::Array3d(0.0, 0.0, 1.0));
    registration->general_factor.set_translation_mask(Eigen::Array3d(1.0, 1.0, 0.0));
  }
  return registration;
}

void SmallGicpRelocalizationNode::loadGlobalMap(const std::string & file_name_param)
{
  std::string file_name = file_name_param;
  if (file_name.empty() && bundle_ && !bundle_->map_pcd_path.empty()) {
    file_name = bundle_->map_pcd_path;
    RCLCPP_INFO(
      this->get_logger(), "prior_pcd_file is not set: registering against the bundle map %s",
      file_name.c_str());
  }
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
  const double now_s = global_machinery_ ? this->now().seconds() : 0.0;
  std::lock_guard<std::mutex> lock(state_mutex_);
  last_scan_time_ = msg->header.stamp;
  *accumulated_cloud_ += *scan;
  if (global_machinery_ && !scan->empty()) {
    pushScan(scan, msg->header.stamp, now_s);
  }
}

void SmallGicpRelocalizationNode::performRegistration()
{
  applySpawnPriorIfNeeded();

  pcl::PointCloud<pcl::PointXYZ>::Ptr registration_cloud(new pcl::PointCloud<pcl::PointXYZ>());
  RegistrationPlan plan;
  rclcpp::Time registration_scan_time;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (accumulated_cloud_->empty()) {
      RCLCPP_WARN(this->get_logger(), "No accumulated points to process.");
      return;
    }
    registration_cloud.swap(accumulated_cloud_);
    accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    // The LIO motion since the previous cycle grows the estimator covariance,
    // whether or not this cycle ends up running GICP.
    const LioMotion motion = lio_health_.consumeMotion();
    estimator_.predict(motion.distance_m, motion.dyaw_rad, motion.dt_s);
    plan = planRegistration();
    registration_scan_time = last_scan_time_;
    if (self_map_enabled_) {
      updateSelfMap(*registration_cloud, registration_scan_time);
    }
    // The pending seed is deliberately NOT cleared here: it is consumed only
    // after a registration attempt was actually run with it (see below), so
    // cycles that bail out early (no TF, ...) cannot lose it.
  }
  if (registration_cloud->empty()) {
    RCLCPP_WARN(this->get_logger(), "No accumulated points to process.");
    return;
  }
  if (self_map_enabled_ && (plan.kind == GuessKind::kTracking || plan.kind == GuessKind::kInitPose)) {
    // Self map mode: tracking is OFF. The map is built from this very LIO
    // session, so registering against it would only confirm the LIO's own
    // drift; no GICP, no observation, no state change from here (SUSPECT and LOST
    // come from the LIO health events only).
    return;
  }
  if (plan.kind == GuessKind::kNone) {
    // LOST without a seed: the pose is unknown and there is nothing to align
    // from. The scan is dropped (the global search, if a map_bundle is loaded,
    // works from its own scan buffer).
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "LOST: waiting for a seed (/initialpose or %s)%s before registering again",
      seed_topic_.c_str(), global_enabled_ ? " or a global relocalization" : "");
    publish_status(false);
    return;
  }
  if (!plan.available) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Skipping GICP until an initial seed is available");
    publish_status(false);
    return;
  }

  // One copy of the pointers for the whole run: a self map swap meanwhile is harmless.
  const MapView map = currentMap();
  if (!map.target) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Skipping GICP: no registration target yet (the self map has no keyframe installed)");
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
      // The scan taken above is dropped (a fresh one arrives next cycle; keeping
      // it would grow without bound if the TF never shows up). The pending seed
      // and its retry budget are untouched, and the failure is reported.
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Skipping grounded GICP: no %s -> %s transform at scan time %.9f: %s",
        odom_frame_.c_str(), robot_base_frame_.c_str(), registration_scan_time.seconds(),
        ex.what());
      publish_status(false);
      return;
    }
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

  const GicpRun run =
    runGicp(*register_, *map.target, *source_, plan.guess, odom_to_base, num_threads_);
  const RegistrationEval & eval = run.eval;
  const double mean_error = run.mean_error;

  std::lock_guard<std::mutex> lock(state_mutex_);
  if (state_machine_.state() != plan.state || lio_epoch_ != plan.lio_epoch) {
    // The LIO faulted or restarted while GICP ran: the result belongs to a
    // situation that no longer exists. The seed and its budget are untouched.
    RCLCPP_WARN(
      this->get_logger(),
      "Discarding registration result: LIO or localization state changed during GICP");
    publish_status(false);
    return;
  }
  const bool accepted = applyRegistration(plan, eval);
  if (accepted) {
    RCLCPP_INFO(
      this->get_logger(),
      "GICP accepted (%s): converged=%d inliers=%zu mean_error=%.6f rank=%d",
      toString(plan.state), run.converged, run.inliers, mean_error, eval.obs.rank);
  } else {
    RCLCPP_WARN(
      this->get_logger(),
      "GICP rejected (%s): converged=%d inliers=%zu mean_error=%.6f finite=%d planar=%d "
      "continuous=%d rank=%d ground_error=%.6f tilt=%.6f thresholds=(%d, %.6f)",
      toString(plan.state), run.converged, run.inliers, mean_error, eval.finite, run.planar,
      eval.continuous, eval.obs.rank, run.ground.height_error, run.ground.tilt,
      min_registration_inliers_, max_registration_mean_error_);
  }
  publish_status(accepted);
}

SmallGicpRelocalizationNode::MapView SmallGicpRelocalizationNode::currentMap() const
{
  std::lock_guard<std::mutex> lock(map_mutex_);
  return MapView{target_, bundle_};
}

void SmallGicpRelocalizationNode::installMap(
  std::shared_ptr<const GicpTarget> target, std::shared_ptr<const MapBundle> bundle)
{
  std::lock_guard<std::mutex> lock(map_mutex_);
  target_ = std::move(target);
  bundle_ = std::move(bundle);
}

SmallGicpRelocalizationNode::GicpRun SmallGicpRelocalizationNode::runGicp(
  GicpRegistration & reg, const GicpTarget & target, const CovarianceCloud & source,
  const Eigen::Isometry3d & guess, const Eigen::Isometry3d & odom_to_base, int num_threads) const
{
  Eigen::Isometry3d initial_guess = guess;
  if (constrain_to_ground_) {
    initial_guess = constrainMapToOdomToGround(initial_guess, odom_to_base, map_ground_z_);
  }

  reg.reduction.num_threads = num_threads;
  reg.rejector.max_dist_sq = max_dist_sq_;
  reg.optimizer.max_iterations = max_iterations_;

  // The target is immutable and only read: safe to share between threads.
  auto result = reg.align(*target.cloud, source, *target.tree, initial_guess);

  GicpRun run;
  run.converged = result.converged;
  run.inliers = result.num_inliers;
  run.mean_error = result.num_inliers == 0U
                     ? std::numeric_limits<double>::infinity()
                     : result.error / static_cast<double>(result.num_inliers);
  const bool finite_transform = result.T_target_source.matrix().allFinite();
  if (constrain_to_ground_ && finite_transform) {
    run.ground = evaluateGroundPlanarity(
      result.T_target_source * odom_to_base, map_ground_z_, max_ground_height_error_,
      max_ground_tilt_rad_);
  }
  run.planar = run.ground.within_limits;

  RegistrationEval & eval = run.eval;
  eval.mean_error = run.mean_error;
  eval.quality_ok =result.num_inliers >= static_cast<std::size_t>(min_registration_inliers_) &&
                    std::isfinite(run.mean_error) && run.mean_error <= max_registration_mean_error_ &&
                    finite_transform && run.planar;
  // Gross mismatch: plenty of support but a bad residual. Too few inliers,
  // non-finite results and non-planar poses stay merely weak.
  eval.mismatch = !eval.quality_ok && finite_transform && run.planar &&
                  result.num_inliers >= static_cast<std::size_t>(min_registration_inliers_) &&
                  run.mean_error > max_registration_mean_error_;
  // initial_guess is the seed when the seed was selected, so the continuity
  // check is measured against the seed, not against the old pose.
  eval.continuous = finite_transform && correctionWithinPlanarLimits(
    initial_guess, result.T_target_source, max_registration_translation_correction_,
    max_registration_yaw_correction_);
  eval.finite = finite_transform;
  if (finite_transform) {
    eval.obs = computeObservability(result.H, result.T_target_source, observability_params_);
    eval.z = fromIsometry(result.T_target_source);
    eval.grounded =
      constrain_to_ground_
        ? constrainMapToOdomToGround(result.T_target_source, odom_to_base, map_ground_z_)
        : result.T_target_source;
  }
  return run;
}

SmallGicpRelocalizationNode::RegistrationPlan SmallGicpRelocalizationNode::planRegistration() const
{
  RegistrationPlan plan;
  plan.state = state_machine_.state();
  plan.lio_epoch = lio_epoch_;
  plan.seed_generation = pending_seed_.generation();
  plan.seed_internal = pending_seed_.pending() && pending_seed_internal_;

  // A pending seed outranks everything: it is an explicit statement about
  // where the robot is. INITIALIZING without a seed falls back to init_pose.
  if (pending_seed_.pending() || plan.state == LocalizationState::INITIALIZING) {
    const InitialGuess selected = selectInitialGuess(
      false, result_t_, pending_seed_.pose(), init_pose_t_, require_seed_for_initial_alignment_);
    plan.guess = selected.guess;
    plan.available = selected.available;
    plan.kind = selected.from_seed ? GuessKind::kSeed : GuessKind::kInitPose;
    return plan;
  }
  switch (plan.state) {
    case LocalizationState::NORMAL:
    case LocalizationState::OBS_DEGRADED:
      plan.guess = result_t_;
      plan.kind = GuessKind::kTracking;
      break;
    case LocalizationState::SUSPECT:
      plan.guess = last_trusted_map_odom_;
      plan.kind = GuessKind::kRecovery;
      break;
    case LocalizationState::LOST:
    case LocalizationState::INITIALIZING:
      plan.kind = GuessKind::kNone;
      break;
  }
  return plan;
}

bool SmallGicpRelocalizationNode::applyRegistration(
  const RegistrationPlan & plan, const RegistrationEval & eval)
{
  state_machine_.advanceTime(this->now().seconds());
  const bool had_output =
    has_published_map_to_odom_ || state_machine_.outputPolicy() != MapOdomSource::kNone;
  const Eigen::Isometry3d prev_map_to_odom =
    has_published_map_to_odom_ ?
    last_published_map_to_odom_ :
    selectMapToOdom(
    state_machine_.state(), result_t_, last_trusted_map_odom_, last_trusted_map_base_,
    latest_odom_to_base_);
  const bool full_rank = eval.finite && eval.obs.valid && eval.obs.full_rank;
  // Used for every attempt that (re)initializes the estimator: seeds, the
  // init_pose alignment and recoveries.
  const bool alignment_ok = eval.quality_ok && full_rank && eval.continuous;
  bool accepted = false;
  bool changed = false;

  switch (plan.kind) {
    case GuessKind::kSeed: {
        // The LIO restart recovery seed adopts a pose nobody confirmed (the
        // robot may have been moved while the LIO restarted), like a global
        // search: it gets the stricter acceptance limit. Operator seeds keep
        // the tracking gate.
        const bool seed_ok = alignment_ok &&
          (!plan.seed_internal || eval.mean_error <= internalSeedMaxMeanError());
        if (alignment_ok && !seed_ok) {
          RCLCPP_WARN(
            this->get_logger(),
            "LIO restart recovery seed rejected: mean_error %.4f above the acceptance limit %.4f",
            eval.mean_error, internalSeedMaxMeanError());
        }
        if (seed_ok) {
          adoptResult(eval);
          changed = state_machine_.onSeedAccepted();
          accepted = true;
        }
        // A rejected seed attempt is retried with the next scan until
        // seed_max_attempts_ is used up, then the seed is dropped.
        if (!pending_seed_.recordAttempt(plan.seed_generation, seed_ok, seed_max_attempts_) &&
          !seed_ok)
        {
          pending_seed_stamp_ns_ = 0;
          RCLCPP_WARN(
            this->get_logger(), "Dropping seed after %d rejected registration attempts",
            seed_max_attempts_);
        }
        break;
      }

    case GuessKind::kInitPose: {
        Observation obs;
        obs.ran = true;
        obs.quality_ok = eval.quality_ok;
        obs.full_rank = full_rank;
        obs.innovation_passed = eval.continuous;
        obs.informative = eval.finite && eval.obs.rank > 0;
        if (alignment_ok) {
          adoptResult(eval);
          accepted = true;
        }
        changed = state_machine_.onObservation(obs);
        break;
      }

    case GuessKind::kRecovery:
      if (alignment_ok) {
        adoptResult(eval);
        accepted = true;
      }
      changed = state_machine_.onRecoveryAttempt(alignment_ok);
      break;

    case GuessKind::kTracking: {
        Innovation innovation;
        if (eval.finite && eval.obs.valid) {
          innovation = estimator_.evaluate(eval.z, eval.obs.covariance, eval.obs.basis);
        }
        Observation obs;
        obs.ran = true;
        obs.quality_ok = eval.quality_ok;
        obs.full_rank = full_rank;
        obs.innovation_passed = innovation.valid && innovation.passed;
        obs.informative = eval.obs.rank > 0 && innovation.valid;
        obs.mismatch = eval.mismatch && obs.informative;
        if (eval.quality_ok && obs.informative && obs.innovation_passed) {
          const TrackingStepResult step = estimator_.checkTrackingStep(
            eval.z, eval.obs.covariance, eval.obs.basis, innovation);
          if (!step.allowed) {
            obs.innovation_passed = false;
            RCLCPP_WARN_THROTTLE(
              this->get_logger(), *this->get_clock(), 1000,
              "GICP tracking jump suppressed pending confirmation (%d/%d): "
              "step=(%.3f m, %.3f rad)",
              step.confirmations, tracking_jump_confirm_count_,
              step.step_translation_m, step.step_yaw_rad);
          } else if (estimator_.update(eval.z, eval.obs.covariance, eval.obs.basis)) {
            result_t_ = applyPlanarPose(estimator_.pose(), eval.grounded);
            accepted = true;
          } else {
            obs.innovation_passed = false;
          }
        } else {
          estimator_.resetTrackingJumpGate();
        }
        if (!accepted && innovation.valid) {
          RCLCPP_DEBUG(
            this->get_logger(),
            "Observation not applied: nis=%.2f/%.2f dof=%d correction=(%.3f m, %.3f rad)",
            innovation.nis, innovation.chi2_threshold, innovation.dof,
            innovation.correction_translation, innovation.correction_yaw);
        }
        changed = state_machine_.onObservation(obs);
        break;
      }

    case GuessKind::kNone:
      break;
  }
  handleStateChange(changed);
  if (had_output && state_machine_.outputPolicy() != MapOdomSource::kNone) {
    const Eigen::Isometry3d new_map_to_odom = selectMapToOdom(
      state_machine_.state(), result_t_, last_trusted_map_odom_, last_trusted_map_base_,
      latest_odom_to_base_);
    if (const auto event = makeJumpEventIfTriggered(
        prev_map_to_odom, new_map_to_odom, false, this->now()))
    {
      if (reloc_jump_pub_) {
        reloc_jump_pub_->publish(*event);
      }
      last_published_map_to_odom_ = new_map_to_odom;
      has_published_map_to_odom_ = true;
    }
  }
  return accepted;
}

void SmallGicpRelocalizationNode::adoptResult(const RegistrationEval & eval)
{
  result_t_ = eval.grounded;
  estimator_.initialize(eval.z, eval.obs.covariance);
  anchorTrusted();
  ++adopt_generation_;
}

void SmallGicpRelocalizationNode::anchorTrusted()
{
  last_trusted_map_odom_ = result_t_;
  last_trusted_map_base_ = result_t_ * latest_odom_to_base_;
  trusted_base_candidates_.clear();
  has_last_trusted_ = true;
}

void SmallGicpRelocalizationNode::handleStateChange(
  bool changed, const std::string & reason_override)
{
  if (!changed) {
    if (!reason_override.empty()) {
      state_reason_ = reason_override;
      publishState();
    }
    return;
  }
  const StateTransition & transition = state_machine_.lastTransition();
  state_reason_ = reason_override.empty() ? transition.reason : reason_override;
  RCLCPP_INFO(
    this->get_logger(), "Localization state %s -> %s: %s", toString(transition.from),
    toString(transition.to), state_reason_.c_str());
  if (state_machine_.trusted()) {
    global_status_.clear();
  }
  if (state_machine_.state() == LocalizationState::LOST) {
    // A new LOST episode starts with the restricted search again.
    lost_phase_ = LostPhase::kNotTried;
  }
  publishPoseTrusted(false);
  publishState();
}

void SmallGicpRelocalizationNode::queueInternalSeed(const Eigen::Isometry3d & map_to_odom)
{
  if (pending_seed_.pending() && !pending_seed_internal_) {
    RCLCPP_INFO(
      this->get_logger(), "Keeping the pending operator seed over the LIO restart recovery seed");
    return;
  }
  pending_seed_.set(map_to_odom);
  pending_seed_internal_ = true;
  RCLCPP_INFO(this->get_logger(), "Queued LIO restart recovery seed (last trusted map->base)");
}

double SmallGicpRelocalizationNode::internalSeedMaxMeanError() const
{
  return std::min(global_params_.max_accept_mean_error, max_registration_mean_error_);
}

double SmallGicpRelocalizationNode::lioClockSeconds()
{
  // LioHealth reports time going backwards as a LIO restart. The system clock
  // is stepped by NTP/chrony (seen: -0.8 s), which would fake a restart and
  // drop to LOST, so real-time runs use a monotonic clock. Simulated time
  // going backwards is a simulation reset and stays a restart.
  const auto clock = this->get_clock();
  if (clock->get_clock_type() == RCL_ROS_TIME && clock->ros_time_is_active()) {
    return clock->now().seconds();
  }
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

geometry_msgs::msg::TransformStamped SmallGicpRelocalizationNode::buildTransformStamped(
  const Eigen::Isometry3d & map_to_odom, const builtin_interfaces::msg::Time & stamp) const
{
  geometry_msgs::msg::TransformStamped transform_stamped;
  transform_stamped.header.stamp = stamp;
  transform_stamped.header.frame_id = map_frame_;
  transform_stamped.child_frame_id = odom_frame_;

  const Eigen::Vector3d translation = map_to_odom.translation();
  const Eigen::Quaterniond rotation(map_to_odom.rotation());

  transform_stamped.transform.translation.x = translation.x();
  transform_stamped.transform.translation.y = translation.y();
  transform_stamped.transform.translation.z = translation.z();
  transform_stamped.transform.rotation.x = rotation.x();
  transform_stamped.transform.rotation.y = rotation.y();
  transform_stamped.transform.rotation.z = rotation.z();
  transform_stamped.transform.rotation.w = rotation.w();
  return transform_stamped;
}

std::optional<thunder_interfaces::msg::RelocJumpEvent>
SmallGicpRelocalizationNode::makeJumpEventIfTriggered(
  const Eigen::Isometry3d & prev_map_to_odom, const Eigen::Isometry3d & new_map_to_odom,
  bool lio_restarted, const builtin_interfaces::msg::Time & stamp) const
{
  const Eigen::Vector3d dp = new_map_to_odom.translation() - prev_map_to_odom.translation();
  const double jump_trans = std::hypot(dp.x(), dp.y());
  const double jump_yaw =
    std::abs(wrapAngle(yawOf(new_map_to_odom) - yawOf(prev_map_to_odom)));

  if (!lio_restarted && jump_trans <= jump_event_translation_thresh_ &&
    jump_yaw <= jump_event_yaw_thresh_)
  {
    return std::nullopt;
  }

  thunder_interfaces::msg::RelocJumpEvent msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = map_frame_;
  msg.jump_translation_m = static_cast<float>(jump_trans);
  msg.jump_yaw_rad = static_cast<float>(jump_yaw);
  msg.lio_restarted = lio_restarted;
  msg.pose_trusted = state_machine_.trusted();
  msg.lio_epoch = static_cast<std::uint32_t>(lio_epoch_);
  return msg;
}

LioEvent SmallGicpRelocalizationNode::processLioHealthSampleLocked(
  double now_s, const Eigen::Isometry3d & sample, bool force_restart)
{
  const LioEvent event =
    force_restart ? lio_health_.forceRestart(now_s, sample) : lio_health_.addSample(now_s, sample);
  bool changed = false;
  switch (event) {
    case LioEvent::kNone:
      latest_odom_to_base_ = sample;
      has_odom_to_base_ = true;
      if (state_machine_.trusted()) {
        last_trusted_map_odom_ = result_t_;
        has_last_trusted_ = true;
        trusted_base_candidates_.push_back(result_t_ * sample);
        while (trusted_base_candidates_.size() > trusted_base_lag_) {
          last_trusted_map_base_ = trusted_base_candidates_.front();
          trusted_base_candidates_.pop_front();
        }
      }
      break;
    case LioEvent::kVelocityFault:
      // The samples of an unconfirmed fault must not become "trusted".
      bumpLioEpoch();
      trusted_base_candidates_.clear();
      latest_odom_to_base_ = sample;
      changed = state_machine_.onLioFault(LioFault::kVelocity);
      break;
    case LioEvent::kDivergence:
      // The sample is dropped by LioHealth; keep the last good odom->base.
      bumpLioEpoch();
      trusted_base_candidates_.clear();
      changed = state_machine_.onLioFault(LioFault::kDivergence);
      break;
    case LioEvent::kRestart:
      // Samples before a restart are good, so the newest one is the last
      // trusted map->base.
      bumpLioEpoch();
      if (!trusted_base_candidates_.empty()) {
        last_trusted_map_base_ = trusted_base_candidates_.back();
      }
      trusted_base_candidates_.clear();
      latest_odom_to_base_ = sample;
      has_odom_to_base_ = true;
      changed = state_machine_.onLioRestart();
      if (state_machine_.hasRecoverySeedHint() && has_last_trusted_) {
        queueInternalSeed(restartRecoverySeed(last_trusted_map_base_, sample));
      }
      break;
  }
  handleStateChange(changed);
  return event;
}

void SmallGicpRelocalizationNode::odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  if (!lio_health_enabled_) {
    return;
  }
  if (!msg->header.frame_id.empty() && msg->header.frame_id != odom_frame_) {
    return;
  }
  if (!msg->child_frame_id.empty() && msg->child_frame_id != robot_base_frame_) {
    return;
  }

  Eigen::Isometry3d sample = Eigen::Isometry3d::Identity();
  const auto & p = msg->pose.pose.position;
  const auto & q_msg = msg->pose.pose.orientation;
  const Eigen::Quaterniond q(q_msg.w, q_msg.x, q_msg.y, q_msg.z);
  const bool pose_finite = std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
    std::isfinite(q_msg.x) && std::isfinite(q_msg.y) && std::isfinite(q_msg.z) &&
    std::isfinite(q_msg.w) && q.squaredNorm() > 1e-12;
  if (pose_finite) {
    sample.translation() << p.x, p.y, p.z;
    sample.linear() = q.normalized().toRotationMatrix();
  } else {
    sample.matrix().setConstant(std::numeric_limits<double>::quiet_NaN());
  }

  const std::int64_t stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
  const builtin_interfaces::msg::Time tf_stamp =
    stamp_ns > 0 ? msg->header.stamp : builtin_interfaces::msg::Time(this->now());
  const double now_s = lioClockSeconds();

  std::optional<geometry_msgs::msg::TransformStamped> immediate_tf;
  std::optional<thunder_interfaces::msg::RelocJumpEvent> jump_event;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_machine_.advanceTime(this->now().seconds());

    const bool backwards_odom_stamp =
      stamp_ns > 0 && last_odom_stamp_ns_ > 0 &&
      (last_odom_stamp_ns_ - stamp_ns) > time_backwards_tolerance_ns_;
    if (!backwards_odom_stamp && stamp_ns != 0 && last_lio_stamp_ns_ != 0 &&
      stamp_ns <= last_lio_stamp_ns_)
    {
      return;
    }
    if (stamp_ns != 0) {
      last_lio_stamp_ns_ = stamp_ns;
      last_odom_stamp_ns_ = stamp_ns;
    }

    const MapOdomSource prev_policy = state_machine_.outputPolicy();
    const Eigen::Isometry3d prev_map_to_odom =
      has_published_map_to_odom_ ?
      last_published_map_to_odom_ :
      selectMapToOdom(
      state_machine_.state(), result_t_, last_trusted_map_odom_, last_trusted_map_base_,
      latest_odom_to_base_);

    const LioEvent ev = processLioHealthSampleLocked(now_s, sample, backwards_odom_stamp);
    if (ev == LioEvent::kRestart) {
      if (state_machine_.outputPolicy() != MapOdomSource::kNone) {
        const Eigen::Isometry3d frozen_map_to_odom = selectMapToOdom(
          state_machine_.state(), result_t_, last_trusted_map_odom_, last_trusted_map_base_,
          latest_odom_to_base_);
        immediate_tf = buildTransformStamped(frozen_map_to_odom, tf_stamp);
        const Eigen::Isometry3d ref_prev =
          (has_published_map_to_odom_ || prev_policy != MapOdomSource::kNone) ?
          prev_map_to_odom :
          frozen_map_to_odom;
        jump_event = makeJumpEventIfTriggered(ref_prev, frozen_map_to_odom, true, tf_stamp);
        last_published_map_to_odom_ = frozen_map_to_odom;
        has_published_map_to_odom_ = true;
      } else if (has_last_trusted_) {
        jump_event = makeJumpEventIfTriggered(
          prev_map_to_odom, prev_map_to_odom, true, tf_stamp);
      }
    } else if (state_machine_.outputPolicy() == MapOdomSource::kFreezeMapBase) {
      const Eigen::Isometry3d frozen_map_to_odom = selectMapToOdom(
        state_machine_.state(), result_t_, last_trusted_map_odom_, last_trusted_map_base_,
        latest_odom_to_base_);
      immediate_tf = buildTransformStamped(frozen_map_to_odom, tf_stamp);
      last_published_map_to_odom_ = frozen_map_to_odom;
      has_published_map_to_odom_ = true;
    }

    if (lio_stale_) {
      lio_stale_ = false;
      publishState();
    }
  }

  if (immediate_tf) {
    tf_broadcaster_->sendTransform(*immediate_tf);
  }
  if (jump_event && reloc_jump_pub_) {
    reloc_jump_pub_->publish(*jump_event);
  }
}

void SmallGicpRelocalizationNode::pollLioHealth()
{
  if (!lio_health_enabled_) {
    return;
  }
  std::optional<Eigen::Isometry3d> sample;
  std::int64_t stamp_ns = 0;
  try {
    const auto transform =
      tf_buffer_->lookupTransform(odom_frame_, robot_base_frame_, tf2::TimePointZero);
    sample = tf2::transformToEigen(transform.transform);
    stamp_ns = rclcpp::Time(transform.header.stamp).nanoseconds();
  } catch (const tf2::TransformException &) {
    // No odom->base yet; staleness is reported below.
  }

  const double now_s = lioClockSeconds();
  std::optional<thunder_interfaces::msg::RelocJumpEvent> jump_event;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_machine_.advanceTime(this->now().seconds());
    // The timer runs faster than the LIO: the same stamp is the same sample seen
    // again and must not refresh the staleness. Also ignore slightly older TF
    // samples if /localization/odometry already processed a newer stamp.
    const bool is_new_tf = sample &&
      (stamp_ns == 0 || last_lio_stamp_ns_ == 0 || stamp_ns > last_lio_stamp_ns_ ||
      (last_lio_stamp_ns_ - stamp_ns) > 100000000LL);
    if (is_new_tf) {
      last_lio_stamp_ns_ = stamp_ns;
      const MapOdomSource prev_policy = state_machine_.outputPolicy();
      const Eigen::Isometry3d prev_map_to_odom =
        has_published_map_to_odom_ ?
        last_published_map_to_odom_ :
        selectMapToOdom(
        state_machine_.state(), result_t_, last_trusted_map_odom_, last_trusted_map_base_,
        latest_odom_to_base_);
      const LioEvent ev = processLioHealthSampleLocked(now_s, *sample, false);
      if (ev == LioEvent::kRestart && state_machine_.outputPolicy() != MapOdomSource::kNone) {
        const Eigen::Isometry3d frozen_map_to_odom = selectMapToOdom(
          state_machine_.state(), result_t_, last_trusted_map_odom_, last_trusted_map_base_,
          latest_odom_to_base_);
        const Eigen::Isometry3d ref_prev =
          (has_published_map_to_odom_ || prev_policy != MapOdomSource::kNone) ?
          prev_map_to_odom :
          frozen_map_to_odom;
        jump_event = makeJumpEventIfTriggered(ref_prev, frozen_map_to_odom, true, this->now());
      }
    }

    const bool stale = lio_health_.isStale(now_s);
    if (stale != lio_stale_) {
      lio_stale_ = stale;
      if (stale) {
        RCLCPP_WARN(
          this->get_logger(), "LIO odom->base (%s -> %s) is stale", odom_frame_.c_str(),
          robot_base_frame_.c_str());
      } else {
        RCLCPP_DEBUG(this->get_logger(), "LIO odom->base is live again");
      }
      publishState();
    }
  }
  if (jump_event && reloc_jump_pub_) {
    reloc_jump_pub_->publish(*jump_event);
  }
}

void SmallGicpRelocalizationNode::publishTransform()
{
  // Piggybacks on the 20 Hz timer: watch the LIO before choosing the output.
  pollLioHealth();
  startSelfMapIfReady();

  Eigen::Isometry3d map_to_odom;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (state_machine_.outputPolicy() == MapOdomSource::kNone) {
      return;
    }
    map_to_odom = selectMapToOdom(
      state_machine_.state(), result_t_, last_trusted_map_odom_, last_trusted_map_base_,
      latest_odom_to_base_);
    last_published_map_to_odom_ = map_to_odom;
    has_published_map_to_odom_ = true;
  }

  // Stamp with the node clock (sim time aware), not the last scan time: the
  // scan time freezes when the cloud stops, which would make tf consumers see
  // an ever older map->odom.
  tf_broadcaster_->sendTransform(buildTransformStamped(map_to_odom, this->now()));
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

  const auto map_to_odom = mapPoseToMapToOdom(map_to_robot_base);
  if (!map_to_odom) {
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  pending_seed_.set(*map_to_odom);
  pending_seed_internal_ = false;
  pending_seed_stamp_ns_ = this->now().nanoseconds();
}

std::optional<Eigen::Isometry3d> SmallGicpRelocalizationNode::mapPoseToMapToOdom(
  const Eigen::Isometry3d & map_to_base)
{
  try {
    const auto transform =
      tf_buffer_->lookupTransform(robot_base_frame_, odom_frame_, tf2::TimePointZero);
    return mapToOdomFromBasePose(map_to_base, tf2::transformToEigen(transform.transform));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN(
      this->get_logger(), "Could not transform pose from %s to %s: %s",
      robot_base_frame_.c_str(), odom_frame_.c_str(), ex.what());
    return std::nullopt;
  }
}

void SmallGicpRelocalizationNode::applySpawnPriorIfNeeded()
{
  // Self map mode: the spawn pose defines the map frame at the start, there is no
  // map to align a seed against (see startSelfMapIfReady()).
  if (!spawn_prior_enabled_ || spawn_prior_applied_ || self_map_enabled_) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (estimator_.initialized() || pending_seed_.pending() || accumulated_cloud_->empty()) {
      return;
    }
  }
  const auto map_to_odom = mapPoseToMapToOdom(spawn_prior_map_to_base_);
  if (!map_to_odom) {
    return;  // odom->base not up yet; retry next cycle
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (estimator_.initialized() || pending_seed_.pending()) {
    return;  // a real seed arrived meanwhile; it wins
  }
  pending_seed_.set(*map_to_odom);
  pending_seed_internal_ = false;
  pending_seed_stamp_ns_ = this->now().nanoseconds();
  spawn_prior_applied_ = true;
  RCLCPP_INFO(this->get_logger(), "Queued spawn prior as the initial map->odom seed");
}

void SmallGicpRelocalizationNode::publishPoseTrusted(bool force)
{
  const bool trusted_now = state_machine_.trusted();
  if (!force && published_trusted_ && *published_trusted_ == trusted_now) {
    return;
  }
  published_trusted_ = trusted_now;
  std_msgs::msg::Bool message;
  message.data = trusted_now;
  pose_trusted_pub_->publish(message);
}

void SmallGicpRelocalizationNode::publishState()
{
  std_msgs::msg::String message;
  message.data = std::string(toString(state_machine_.state())) + ": " + state_reason_;
  if (lio_health_enabled_ && lio_stale_) {
    message.data += " [lio stale]";
  }
  if (!global_status_.empty()) {
    message.data += " [global: " + global_status_ + "]";
  }
  if (self_map_enabled_) {
    message.data += " [self map: kf=" + std::to_string(self_map_keyframes_) +
      " pts=" + std::to_string(self_map_points_) + "]";
  }
  state_pub_->publish(message);
}

void SmallGicpRelocalizationNode::publishStatusTopics()
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  publishPoseTrusted(true);
  publishState();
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

// ---------------------------------------------------------------------------
// Self map mode
// ---------------------------------------------------------------------------

void SmallGicpRelocalizationNode::startSelfMapIfReady()
{
  if (!self_map_enabled_ || self_map_started_) {
    return;  // only the executor thread writes self_map_started_
  }
  Eigen::Isometry3d odom_to_base;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!has_odom_to_base_) {
      return;
    }
    if (state_machine_.state() != LocalizationState::INITIALIZING) {
      self_map_started_ = true;  // somebody else (an operator seed) initialized the pose
      return;
    }
    odom_to_base = latest_odom_to_base_;
  }
  // The map frame starts at the configured pose: init_pose, or the spawn prior
  // pose (converted with the current odom->base like /initialpose).
  Eigen::Isometry3d map_to_odom = init_pose_t_;
  if (spawn_prior_enabled_) {
    const auto spawn = mapPoseToMapToOdom(spawn_prior_map_to_base_);
    if (!spawn) {
      return;  // retried at the next tick
    }
    map_to_odom = *spawn;
  } else if (constrain_to_ground_) {
    map_to_odom = constrainMapToOdomToGround(map_to_odom, odom_to_base, map_ground_z_);
  }

  std::lock_guard<std::mutex> lock(state_mutex_);
  if (self_map_started_ || state_machine_.state() != LocalizationState::INITIALIZING) {
    self_map_started_ = true;
    return;
  }
  result_t_ = map_to_odom;
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  covariance.diagonal() << kSelfMapStartSigmaXy * kSelfMapStartSigmaXy,
    kSelfMapStartSigmaXy * kSelfMapStartSigmaXy, kSelfMapStartSigmaYaw * kSelfMapStartSigmaYaw;
  estimator_.initialize(fromIsometry(result_t_), covariance);
  anchorTrusted();
  ++adopt_generation_;
  self_map_started_ = true;
  const Pose2 start = fromIsometry(result_t_ * latest_odom_to_base_);
  RCLCPP_INFO(
    this->get_logger(),
    "Self map mode started: map->odom = %s (map->base %.2f, %.2f, %.1f deg); the first scans "
    "become the self map",
    spawn_prior_enabled_ ? "spawn prior pose" : "init_pose", start.x, start.y,
    start.yaw * kRadToDeg);
  handleStateChange(
    state_machine_.onSeedAccepted(),
    "self map mode: the map frame starts at the LIO odom frame (no prior map)");
}

void SmallGicpRelocalizationNode::updateSelfMap(
  const pcl::PointCloud<pcl::PointXYZ> & cloud, const rclcpp::Time & scan_time)
{
  const bool stable = lio_epoch_ == self_map_last_epoch_ &&
    adopt_generation_ == self_map_last_adopt_;
  self_map_last_epoch_ = lio_epoch_;
  self_map_last_adopt_ = adopt_generation_;
  const double now_s = this->now().seconds();

  // Only trusted time builds the map: NORMAL, no seed under way (the pose is about
  // to be replaced), no LIO velocity fault, a live odom->base, and a cycle whose
  // scans all belong to one odom frame and one map->odom.
  const bool can_map = self_map_started_ && stable &&
    state_machine_.state() == LocalizationState::NORMAL && !pending_seed_.pending() &&
    !lio_health_.velocityFaultActive() && has_odom_to_base_ && !lio_stale_;
  if (can_map) {
    Eigen::Isometry3d odom_to_base = latest_odom_to_base_;
    try {
      odom_to_base = tf2::transformToEigen(
        tf_buffer_->lookupTransform(odom_frame_, robot_base_frame_, scan_time).transform);
    } catch (const tf2::TransformException &) {
      // The latest sample is the best available pose.
    }
    const Eigen::Isometry3d map_to_odom = result_t_;
    const Eigen::Isometry3d map_to_base = map_to_odom * odom_to_base;
    const Eigen::Isometry3f to_map = map_to_odom.cast<float>();
    std::vector<Eigen::Vector3f> points;
    points.reserve(cloud.size());
    for (const pcl::PointXYZ & p : cloud.points) {
      if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
        points.push_back(to_map * Eigen::Vector3f(p.x, p.y, p.z));
      }
    }
    self_map_builder_->addScan(
      fromIsometry(map_to_base), points, map_to_base.translation().z());
    self_map_keyframes_ = self_map_builder_->keyframeCount();
    self_map_points_ = self_map_builder_->pointCount();
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000, "Self map: kf=%zu pts=%zu (installed kf=%zu)",
      self_map_keyframes_, self_map_points_, self_map_installed_keyframes_.load());
  }
  maybeRefreshSelfMap(now_s);
}

void SmallGicpRelocalizationNode::maybeRefreshSelfMap(double now_s)
{
  if (self_map_builder_->version() == self_map_submitted_version_ ||
    now_s - self_map_last_submit_s_ < self_map_params_.refresh_period_s)
  {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(self_map_mutex_);
    if (self_map_busy_) {
      return;  // single flight: the next cycle tries again
    }
  }
  // snapshot() copies the descriptors and points; the thread only gets the
  // immutable result, the builder stays on this thread.
  std::shared_ptr<const SelfMapSnapshot> snapshot = self_map_builder_->snapshot();
  self_map_submitted_version_ = snapshot->version;
  self_map_last_submit_s_ = now_s;
  {
    std::lock_guard<std::mutex> lock(self_map_mutex_);
    self_map_job_ = std::move(snapshot);
    self_map_busy_ = true;
  }
  self_map_cv_.notify_one();
}

void SmallGicpRelocalizationNode::selfMapWorkerLoop()
{
  while (true) {
    std::shared_ptr<const SelfMapSnapshot> snapshot;
    {
      std::unique_lock<std::mutex> lock(self_map_mutex_);
      self_map_cv_.wait(lock, [this] {return self_map_stop_ || self_map_job_ != nullptr;});
      if (self_map_stop_) {
        return;
      }
      snapshot = std::move(self_map_job_);
      self_map_job_.reset();
    }
    try {
      const auto start = std::chrono::steady_clock::now();
      auto target = buildGicpTarget(
        snapshot->map_points, global_leaf_size_, num_neighbors_, global_params_.num_threads);
      if (target) {
        // The bundle aliases the snapshot (no copy of the descriptors); the
        // snapshot lives as long as any user of the bundle.
        const std::shared_ptr<const MapBundle> bundle(snapshot, &snapshot->bundle);
        const std::size_t target_points = target->size();
        installMap(std::move(target), bundle);
        self_map_installed_keyframes_ = snapshot->keyframe_count;
        const bool first_search_map = !global_enabled_ &&
          snapshot->keyframe_count >= static_cast<std::size_t>(
          self_map_params_.min_keyframes_for_search);
        if (first_search_map) {
          global_enabled_ = true;  // after installMap(): the bundle is set
        }
        RCLCPP_INFO(
          this->get_logger(),
          "Self map installed: %zu keyframes, %zu map points, target %zu points (%.2f s)%s",
          snapshot->keyframe_count, snapshot->map_points.size(), target_points,
          std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(),
          first_search_map ? "; global search enabled" : "");
      } else {
        RCLCPP_WARN(
          this->get_logger(), "Self map not installed: too few usable points (%zu)",
          snapshot->map_points.size());
      }
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(this->get_logger(), "Self map rebuild failed: %s", ex.what());
    }
    snapshot.reset();
    std::lock_guard<std::mutex> lock(self_map_mutex_);
    self_map_busy_ = false;
  }
}

std::string SmallGicpRelocalizationNode::selfMapTooSmallText() const
{
  return "self map too small (" + std::to_string(self_map_installed_keyframes_.load()) +
         " of " + std::to_string(self_map_params_.min_keyframes_for_search) +
         " keyframes installed)";
}

void SmallGicpRelocalizationNode::updateSelfMapSearchStatus(double /*now_s*/)
{
  static const std::string kPrefix = "self map too small";
  const bool stale_text = global_status_.compare(0, kPrefix.size(), kPrefix) == 0;
  if (global_enabled_) {
    if (stale_text) {
      setGlobalStatus("");
    }
    return;
  }
  // The automatic search would start here (see globalTrigger()).
  const bool searching = state_machine_.state() == LocalizationState::LOST ||
    (state_machine_.state() == LocalizationState::SUSPECT &&
    state_machine_.recoveryFailures() >= 1);
  if (searching) {
    const std::string text = selfMapTooSmallText();
    if (global_status_ != text) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Cannot search the place of the robot: %s", text.c_str());
    }
    setGlobalStatus(text);
  } else if (stale_text) {
    setGlobalStatus("");
  }
}

// ---------------------------------------------------------------------------
// Global relocalization
// ---------------------------------------------------------------------------

const char * SmallGicpRelocalizationNode::modeName(GlobalMode mode)
{
  switch (mode) {
    case GlobalMode::kGlobal:
      return "global";
    case GlobalMode::kSpawnPrior:
      return "spawn prior";
    case GlobalMode::kSuspectLocal:
      return "suspect, local then global";
    case GlobalMode::kLostLocal:
      return "lost, restricted";
    case GlobalMode::kLostGlobal:
      return "lost, unrestricted";
  }
  return "?";
}

std::string SmallGicpRelocalizationNode::lostModeLabel(
  GlobalMode mode, const std::optional<PositionPrior> & prior)
{
  if (mode == GlobalMode::kLostLocal) {
    char label[64];
    std::snprintf(label, sizeof(label), "lost restricted (r=%.1f m)", prior ? prior->radius : 0.0);
    return label;
  }
  if (mode == GlobalMode::kLostGlobal) {
    return "lost unrestricted";
  }
  return std::string();
}

void SmallGicpRelocalizationNode::bumpLioEpoch()
{
  ++lio_epoch_;
  // The scans in the buffer belong to the odom frame before the fault.
  clearScanBuffer();
  // Same for the scans accumulated for the next registration cycle: they still
  // agree with the last trusted map->odom, so a recovery from that guess would
  // be satisfied by stale data and report a trusted pose after the jump.
  // (Callers hold state_mutex_, like registeredPcdCallback.)
  accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
}

void SmallGicpRelocalizationNode::clearScanBuffer()
{
  scan_buffer_.clear();
  scan_buffer_started_ = false;
}

void SmallGicpRelocalizationNode::pruneScanBuffer(double now_s)
{
  while (!scan_buffer_.empty() &&
    scan_buffer_.front().received_s < now_s - global_params_.query_accumulation_s)
  {
    scan_buffer_.pop_front();
  }
}

void SmallGicpRelocalizationNode::pushScan(
  const std::shared_ptr<const pcl::PointCloud<pcl::PointXYZ>> & cloud, const rclcpp::Time & stamp,
  double now_s)
{
  pruneScanBuffer(now_s);
  if (scan_buffer_.empty()) {
    // First scan after a clear or a gap: the buffer has to fill up again.
    scan_buffer_started_ = true;
    scan_buffer_start_s_ = now_s;
  }
  scan_buffer_.push_back(BufferedScan{cloud, stamp, now_s});
}

bool SmallGicpRelocalizationNode::scanBufferWarm(double now_s) const
{
  return scan_buffer_started_ && !scan_buffer_.empty() &&
         now_s - scan_buffer_start_s_ >= global_params_.query_accumulation_s - 1e-6 &&
         now_s - scan_buffer_.back().received_s <=
         std::max(1.0, global_params_.query_accumulation_s);
}

void SmallGicpRelocalizationNode::setGlobalStatus(const std::string & status)
{
  if (status == global_status_) {
    return;
  }
  global_status_ = status;
  publishState();
}

std::optional<SmallGicpRelocalizationNode::GlobalTrigger>
SmallGicpRelocalizationNode::globalTrigger(double now_s)
{
  if (force_global_requested_) {
    GlobalTrigger forced;
    forced.forced = true;
    return forced;
  }
  if (now_s < next_global_allowed_s_) {
    return std::nullopt;
  }
  GlobalTrigger trigger;
  switch (state_machine_.state()) {
    case LocalizationState::INITIALIZING: {
        // A pending seed (operator, topic or the queued spawn prior) is the
        // cheap path and goes first.
        if (pending_seed_.pending()) {
          return std::nullopt;
        }
        if (spawn_prior_enabled_) {
          // The spawn seed was dropped without an accepted alignment: search
          // around the spawn point only. Without candidates in that radius the
          // node stays INITIALIZING; ~/relocalize searches the whole map.
          if (!spawn_prior_applied_) {
            return std::nullopt;
          }
          PositionPrior prior;
          prior.xy = spawn_prior_map_to_base_.translation().head<2>();
          prior.radius = global_params_.spawn_prior_radius;
          prior.yaw = yawOf(spawn_prior_map_to_base_);
          prior.yaw_sigma = global_params_.spawn_prior_yaw_sigma;
          trigger.mode = GlobalMode::kSpawnPrior;
          trigger.prior = prior;
          return trigger;
        }
        if (!require_seed_for_initial_alignment_ &&
          (!init_wait_started_ || now_s - init_wait_start_s_ < global_params_.init_timeout_s))
        {
          return std::nullopt;  // the init_pose alignment gets init_timeout_s
        }
        return trigger;
      }
    case LocalizationState::LOST: {
        if (pending_seed_.pending()) {
          return std::nullopt;
        }
        // The last trusted pose is the best prior there is: search around it
        // first (a place and its point symmetric twin are told apart by
        // distance), the whole map only when that ended without a pose.
        state_machine_.advanceTime(now_s);
        const LostSearchChoice choice = chooseLostSearch(
          has_last_trusted_, lost_phase_, state_machine_.timeInState(),
          global_params_.lost_unrestricted_after_s);
        if (choice == LostSearchChoice::kRestricted) {
          PositionPrior prior;
          prior.xy = last_trusted_map_base_.translation().head<2>();
          prior.radius = global_params_.lost_radius;  // no yaw prior
          trigger.mode = GlobalMode::kLostLocal;
          trigger.prior = prior;
        } else {
          trigger.mode = GlobalMode::kLostGlobal;
        }
        return trigger;
      }
    case LocalizationState::SUSPECT: {
        // The cheap recovery from the last trusted map->odom goes first; the
        // search starts once that failed.
        if (pending_seed_.pending() || state_machine_.recoveryFailures() < 1) {
          return std::nullopt;
        }
        if (has_last_trusted_) {
          PositionPrior prior;
          prior.xy = last_trusted_map_base_.translation().head<2>();
          prior.radius = global_params_.suspect_radius;
          prior.yaw = yawOf(last_trusted_map_base_);
          prior.yaw_sigma = global_params_.suspect_yaw_sigma;
          trigger.mode = GlobalMode::kSuspectLocal;
          trigger.prior = prior;
        }
        return trigger;
      }
    case LocalizationState::NORMAL:
    case LocalizationState::OBS_DEGRADED:
      break;
  }
  return std::nullopt;
}

bool SmallGicpRelocalizationNode::launchGlobalSearch(const GlobalTrigger & trigger, double now_s)
{
  if (!scanBufferWarm(now_s)) {
    return false;
  }
  // The job works on this copy of the map, whatever the self map rebuild swaps meanwhile.
  const MapView map = currentMap();
  if (!map.target || !map.bundle) {
    return false;
  }
  // Pose of the base in odom at the newest scan: the reference of the query
  // frame and of the candidate poses. The scans themselves are registered
  // clouds in the odom frame, so no per-scan transform is needed to merge
  // them; only a fall back to the latest TF can shift the reference by the
  // motion since the scan.
  const rclcpp::Time stamp = scan_buffer_.back().stamp;
  Eigen::Isometry3d ref = Eigen::Isometry3d::Identity();
  try {
    ref = tf2::transformToEigen(
      tf_buffer_->lookupTransform(odom_frame_, robot_base_frame_, stamp).transform);
  } catch (const tf2::TransformException &) {
    try {
      ref = tf2::transformToEigen(
        tf_buffer_->lookupTransform(odom_frame_, robot_base_frame_, tf2::TimePointZero).transform);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Global search waits for %s -> %s: %s", odom_frame_.c_str(), robot_base_frame_.c_str(),
        ex.what());
      return false;
    }
  }

  GlobalSearchJob job;
  job.id = ++global_job_counter_;
  job.target = map.target;
  job.bundle = map.bundle;
  job.mode = trigger.mode;
  job.forced = trigger.forced;
  job.prior = trigger.prior;
  job.scans.reserve(scan_buffer_.size());
  for (const BufferedScan & scan : scan_buffer_) {
    job.scans.push_back(scan.cloud);
  }
  job.ref_odom_to_base = ref;
  job.launch_state = state_machine_.state();
  job.lio_epoch = lio_epoch_;
  job.seed_generation = pending_seed_.generation();
  job.adopt_generation = adopt_generation_;
  const GlobalMode mode = job.mode;
  const bool forced = job.forced;
  const std::size_t scan_count = job.scans.size();
  if (!submitGlobalJob(std::move(job))) {
    return false;
  }
  force_global_requested_ = false;
  const std::string label = lostModeLabel(mode, trigger.prior);
  setGlobalStatus(
    forced ? "searching (requested)" :
    label.empty() ? "searching" : "searching (" + label + ")");
  RCLCPP_INFO(
    this->get_logger(), "Global relocalization search started (%s%s, state %s, %zu scans)",
    modeName(mode), forced ? ", requested" : "",
    toString(state_machine_.state()), scan_count);
  return true;
}

bool SmallGicpRelocalizationNode::submitGlobalJob(GlobalSearchJob job)
{
  {
    std::lock_guard<std::mutex> lock(global_mutex_);
    if (global_busy_) {
      return false;
    }
    global_job_ = std::move(job);
    global_busy_ = true;
  }
  global_cv_.notify_one();
  return true;
}

std::optional<SmallGicpRelocalizationNode::GlobalSearchResult>
SmallGicpRelocalizationNode::takeGlobalResult()
{
  std::lock_guard<std::mutex> lock(global_mutex_);
  if (!global_result_) {
    return std::nullopt;
  }
  std::optional<GlobalSearchResult> out = std::move(global_result_);
  global_result_.reset();
  global_busy_ = false;
  return out;
}

bool SmallGicpRelocalizationNode::globalBusy()
{
  std::lock_guard<std::mutex> lock(global_mutex_);
  return global_busy_;
}

void SmallGicpRelocalizationNode::globalRelocTick()
{
  std::optional<GlobalSearchResult> finished = takeGlobalResult();
  const double now_s = this->now().seconds();
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (finished) {
    applyGlobalResult(*finished, now_s);
  }
  pruneScanBuffer(now_s);
  if (self_map_enabled_) {
    updateSelfMapSearchStatus(now_s);
  }
  if (!global_enabled_) {
    return;
  }
  if (globalBusy()) {
    return;
  }
  if (state_machine_.state() == LocalizationState::INITIALIZING && !init_wait_started_ &&
    scanBufferWarm(now_s))
  {
    init_wait_started_ = true;
    init_wait_start_s_ = now_s;
  }
  if (const auto trigger = globalTrigger(now_s)) {
    launchGlobalSearch(*trigger, now_s);
  }
}

void SmallGicpRelocalizationNode::applyGlobalResult(const GlobalSearchResult & result, double now_s)
{
  state_machine_.advanceTime(now_s);
  const GlobalSearchJob & job = result.job;
  const LocalizationState current = state_machine_.state();
  if (result.outcome == GlobalOutcome::kAborted) {
    RCLCPP_WARN(this->get_logger(), "Global relocalization search was aborted");
    setGlobalStatus("");
    next_global_allowed_s_ = now_s + global_params_.retry_period_s;
    return;
  }

  // The situation the search was started in has to still hold, else the
  // answer is about something else (the LIO restarted, a seed or another
  // result re-initialized the estimate, the state moved on). An automatic
  // search from SUSPECT may legitimately end in LOST (failed recoveries).
  bool state_ok = true;
  if (!job.forced) {
    state_ok = job.launch_state == LocalizationState::INITIALIZING ?
      current == LocalizationState::INITIALIZING :
      (current == LocalizationState::SUSPECT || current == LocalizationState::LOST);
  }
  if (
    job.lio_epoch != lio_epoch_ || job.seed_generation != pending_seed_.generation() ||
    job.adopt_generation != adopt_generation_ || !state_ok)
  {
    RCLCPP_INFO(
      this->get_logger(),
      "Discarding the global relocalization result (%s): the situation changed during the search",
      result.outcome == GlobalOutcome::kAccepted ? "accepted" : "not accepted");
    setGlobalStatus("");
    next_global_allowed_s_ = now_s;
    return;
  }

  char text[320];
  if (result.outcome == GlobalOutcome::kAccepted) {
    const bool had_output =
      has_published_map_to_odom_ || state_machine_.outputPolicy() != MapOdomSource::kNone;
    const Eigen::Isometry3d prev_map_to_odom =
      has_published_map_to_odom_ ?
      last_published_map_to_odom_ :
      selectMapToOdom(
      state_machine_.state(), result_t_, last_trusted_map_odom_, last_trusted_map_base_,
      latest_odom_to_base_);
    adoptResult(result.eval);
    // A verified pose supersedes whatever seed was still being retried.
    pending_seed_.clear();
    pending_seed_stamp_ns_ = 0;
    pending_seed_internal_ = false;
    std::snprintf(
      text, sizeof(text),
      "global relocalization accepted: candidate kf=%d dist=%.3f yaw=%.1fdeg mean_error=%.4f "
      "hypotheses=%d time=%.2fs pose=(%.2f, %.2f) candidates=%zu mode=%s",
      result.candidate.keyframe_id, result.candidate.distance,
      result.map_to_base.yaw * kRadToDeg, result.mean_error, result.hypotheses,
      result.elapsed_s, result.map_to_base.x, result.map_to_base.y, result.candidate_count,
      modeName(job.mode));
    RCLCPP_INFO(this->get_logger(), "%s", text);
    global_status_.clear();
    handleStateChange(state_machine_.onSeedAccepted(), text);
    if (had_output && state_machine_.outputPolicy() != MapOdomSource::kNone) {
      const Eigen::Isometry3d new_map_to_odom = selectMapToOdom(
        state_machine_.state(), result_t_, last_trusted_map_odom_, last_trusted_map_base_,
        latest_odom_to_base_);
      if (const auto event = makeJumpEventIfTriggered(
          prev_map_to_odom, new_map_to_odom, false, this->now()))
      {
        if (reloc_jump_pub_) {
          reloc_jump_pub_->publish(*event);
        }
        last_published_map_to_odom_ = new_map_to_odom;
        has_published_map_to_odom_ = true;
      }
    }
    return;
  }

  switch (result.outcome) {
    case GlobalOutcome::kAmbiguous:
      std::snprintf(
        text, sizeof(text),
        "ambiguous: (%.2f, %.2f, %.1fdeg err %.4f) vs (%.2f, %.2f, %.1fdeg err %.4f)",
        result.pose_a.x, result.pose_a.y, result.pose_a.yaw * kRadToDeg, result.error_a,
        result.pose_b.x, result.pose_b.y, result.pose_b.yaw * kRadToDeg, result.error_b);
      break;
    case GlobalOutcome::kAboveMaxError:
      std::snprintf(
        text, sizeof(text),
        "best pose (%.2f, %.2f, %.1fdeg) has mean error %.4f above max_accept_mean_error %.4f "
        "(%zu candidates, %d hypotheses)",
        result.pose_a.x, result.pose_a.y, result.pose_a.yaw * kRadToDeg, result.error_a,
        std::min(global_params_.max_accept_mean_error, max_registration_mean_error_),
        result.candidate_count, result.hypotheses);
      break;
    case GlobalOutcome::kNoCandidates:
      if (job.mode == GlobalMode::kSpawnPrior && job.prior) {
        std::snprintf(
          text, sizeof(text), "no candidate within %.1f m of the spawn prior", job.prior->radius);
      } else if (job.mode == GlobalMode::kLostLocal && job.prior) {
        std::snprintf(
          text, sizeof(text), "no candidate within %.1f m of the last trusted pose",
          job.prior->radius);
      } else {
        std::snprintf(text, sizeof(text), "no matching candidate");
      }
      break;
    case GlobalOutcome::kInsufficientPoints:
      std::snprintf(text, sizeof(text), "query scan too sparse (%zu points)", result.query_points);
      break;
    default:
      std::snprintf(
        text, sizeof(text), "no candidate verified (%zu candidates, %d hypotheses)",
        result.candidate_count, result.hypotheses);
      break;
  }
  RCLCPP_WARN(
    this->get_logger(),
    "Global relocalization failed (%s, state %s): %s [%.2fs]", modeName(job.mode),
    toString(current), text, result.elapsed_s);
  if (job.mode == GlobalMode::kSuspectLocal && job.prior &&
    (result.outcome == GlobalOutcome::kNoValidHypothesis ||
    result.outcome == GlobalOutcome::kNoCandidates))
  {
    // A kidnap farther than the radius cannot be found by this search.
    RCLCPP_INFO(
      this->get_logger(),
      "SUSPECT local search: no candidate verified within %.1f m of the last trusted pose "
      "(global_reloc.suspect_radius); a robot moved farther than that is not found by this search",
      job.prior->radius);
  }
  // Which LOST search ran, for the next trigger and for the status text.
  std::string status = text;
  const std::string label = lostModeLabel(job.mode, job.prior);
  if (!label.empty()) {
    status = label + ": " + status;
    if (result.outcome != GlobalOutcome::kInsufficientPoints) {
      if (job.mode == GlobalMode::kLostGlobal) {
        lost_phase_ = LostPhase::kUnrestricted;
      } else if (current == LocalizationState::LOST) {
        // Ambiguous: the unrestricted search would only have more rivals.
        lost_phase_ = result.outcome == GlobalOutcome::kAmbiguous ?
          LostPhase::kRestrictedAmbiguous : LostPhase::kRestrictedFailed;
      }
    }
  }
  setGlobalStatus(status);
  if (result.outcome == GlobalOutcome::kInsufficientPoints) {
    next_global_allowed_s_ = now_s + 0.5;
    return;
  }
  next_global_allowed_s_ = now_s + global_params_.retry_period_s;
  if (job.launch_state == LocalizationState::SUSPECT && current == LocalizationState::SUSPECT) {
    handleStateChange(state_machine_.onRecoveryAttempt(false));
  }
}

void SmallGicpRelocalizationNode::relocalizeService(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  if (!global_enabled_) {
    response->success = false;
    response->message = self_map_enabled_ ?
      selfMapTooSmallText() : "no map_bundle loaded: global relocalization is disabled";
    return;
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    force_global_requested_ = true;
  }
  RCLCPP_INFO(this->get_logger(), "Global relocalization requested via ~/relocalize");
  response->success = true;
  response->message = "global relocalization requested";
}

void SmallGicpRelocalizationNode::globalWorkerLoop()
{
  // The registration object is not shared with the registration timer.
  std::unique_ptr<GicpRegistration> reg = makeRegistration();
  while (true) {
    GlobalSearchJob job;
    {
      std::unique_lock<std::mutex> lock(global_mutex_);
      global_cv_.wait(lock, [this] {return global_stop_.load() || global_job_.has_value();});
      if (global_stop_) {
        return;
      }
      job = std::move(*global_job_);
      global_job_.reset();
    }
    GlobalSearchResult result;
    try {
      result = runGlobalSearch(job, *reg);
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(this->get_logger(), "Global relocalization search failed: %s", ex.what());
      result = GlobalSearchResult();
      result.job = job;
      result.outcome = GlobalOutcome::kAborted;
    }
    result.job.scans.clear();
    result.job.target.reset();
    result.job.bundle.reset();
    job = GlobalSearchJob();  // drop the map copy before the next (long) wait
    std::lock_guard<std::mutex> lock(global_mutex_);
    global_result_ = std::move(result);
  }
}

SmallGicpRelocalizationNode::GlobalSearchResult SmallGicpRelocalizationNode::runGlobalSearch(
  const GlobalSearchJob & job, GicpRegistration & reg) const
{
  const auto start = std::chrono::steady_clock::now();
  const auto elapsed = [&start]() {
      return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    };
  GlobalSearchResult out;
  out.job = job;
  out.job.scans.clear();
  // The map of this job (copied when it was built; the self map may be swapped meanwhile).
  const MapBundle & bundle = *job.bundle;

  // Registered clouds are in the odom frame: the union is exact.
  pcl::PointCloud<pcl::PointXYZ> merged;
  for (const auto & scan : job.scans) {
    merged += *scan;
  }
  std::vector<Eigen::Vector3f> odom_points;
  odom_points.reserve(merged.size());
  for (const pcl::PointXYZ & p : merged.points) {
    if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
      odom_points.emplace_back(p.x, p.y, p.z);
    }
  }

  const std::vector<Eigen::Vector3f> query = buildQueryPoints(
    odom_points, job.ref_odom_to_base, bundle.params.max_radius,
    global_params_.query_voxel_size, query_height_offset_);
  out.query_points = query.size();
  if (query.size() < static_cast<std::size_t>(global_params_.min_query_points)) {
    out.outcome = GlobalOutcome::kInsufficientPoints;
    out.elapsed_s = elapsed();
    return out;
  }

  const Descriptor descriptor = makeScanContext(query, bundle.params);
  // Search a pool, then keep the best distinct places (see GlobalRelocParams).
  SearchParams pool = global_params_.search;
  pool.top_k *= kCandidatePoolFactor;
  std::size_t max_candidates = static_cast<std::size_t>(global_params_.search.top_k);
  std::vector<Candidate> candidates;
  switch (job.mode) {
    case GlobalMode::kGlobal:
    case GlobalMode::kLostGlobal:
      candidates = searchCandidates(bundle, descriptor, pool, std::nullopt);
      break;
    case GlobalMode::kSpawnPrior:
    case GlobalMode::kLostLocal:
      candidates = searchCandidates(bundle, descriptor, pool, job.prior);
      break;
    case GlobalMode::kSuspectLocal:
      candidates = searchLocalThenGlobal(
        bundle, descriptor, pool, job.prior, global_params_.suspect_global_fallback_candidates);
      max_candidates += static_cast<std::size_t>(global_params_.suspect_global_fallback_candidates);
      break;
  }
  out.pool_count = candidates.size();
  candidates = suppressNearbyCandidates(
    candidates, global_params_.candidate_nms_radius, max_candidates);
  out.candidate_count = candidates.size();
  if (!candidates.empty()) {
    out.candidate_distance_min = candidates.front().distance;
    out.candidate_distance_max = candidates.front().distance;
    for (const Candidate & c : candidates) {
      out.candidate_distance_min = std::min(out.candidate_distance_min, c.distance);
      out.candidate_distance_max = std::max(out.candidate_distance_max, c.distance);
    }
  }
  // One line per search: shows whether the descriptor distance threshold or
  // the yaw gate cut the list (a place whose distance is close to the
  // threshold is the first to disappear).
  RCLCPP_INFO(
    this->get_logger(),
    "Global candidates (%s): %zu in the pool, %zu distinct places, descriptor distance "
    "%.3f..%.3f (distance_threshold %.2f, yaw gate %.1f sigma)",
    modeName(job.mode), out.pool_count, out.candidate_count, out.candidate_distance_min,
    out.candidate_distance_max, global_params_.search.distance_threshold,
    global_params_.search.yaw_gate_sigmas);
  if (candidates.empty()) {
    out.outcome = GlobalOutcome::kNoCandidates;
    out.elapsed_s = elapsed();
    return out;
  }

  const int threads = global_params_.num_threads;
  const auto source = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, CovarianceCloud>(merged, registered_leaf_size_, threads);
  small_gicp::estimate_covariances_omp(*source, num_neighbors_, threads);

  // The evaluator keeps the full evaluation of every run (indexed like the
  // verification records) for the winner.
  std::vector<RegistrationEval> evals;
  const Eigen::Isometry3d base_to_odom = job.ref_odom_to_base.inverse();
  const HypothesisEvaluator evaluator = [&](const Candidate & candidate, double yaw) {
      Eigen::Isometry3d map_to_base = Eigen::Isometry3d::Identity();
      map_to_base.translation() << candidate.xy.x(), candidate.xy.y(), map_ground_z_;
      map_to_base.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      const GicpRun run = runGicp(
        reg, *job.target, *source, mapToOdomFromBasePose(map_to_base, base_to_odom),
        job.ref_odom_to_base, threads);
      const RegistrationEval & eval = run.eval;
      HypothesisOutcome outcome;
      outcome.plausible = eval.quality_ok && eval.continuous && eval.finite && eval.obs.valid &&
        static_cast<double>(run.inliers) >=
        global_params_.min_inlier_ratio * static_cast<double>(source->size());
      outcome.acceptable = outcome.plausible && eval.obs.full_rank;
      outcome.mean_error = run.mean_error;
      outcome.inliers = run.inliers;
      if (eval.finite) {
        outcome.map_to_base = fromIsometry(eval.grounded * job.ref_odom_to_base);
      }
      evals.push_back(eval);
      return outcome;
    };

  VerificationParams verification;
  verification.sweep_count = global_params_.sweep_count;
  verification.max_hypotheses = global_params_.max_hypotheses;
  verification.max_time_s = global_params_.max_time_s;
  verification.early_accept_mean_error =
    global_params_.early_accept_mean_error > 0.0 ?
    global_params_.early_accept_mean_error : 0.6 * max_registration_mean_error_;
  // A winner above the acceptance limit is rejected anyway: the early exit
  // never waits for more than that. The tracking gate already bounds every
  // hypothesis (quality_ok), so the effective limit is the smaller of the two.
  verification.max_accept_mean_error =
    std::min(global_params_.max_accept_mean_error, max_registration_mean_error_);
  verification.early_accept_mean_error =
    std::min(verification.early_accept_mean_error, verification.max_accept_mean_error);
  verification.early_accept_min_inliers =
    2U * static_cast<std::size_t>(min_registration_inliers_);
  verification.ambiguity_ratio = global_params_.ambiguity_ratio;
  verification.ambiguity_distance_m = global_params_.ambiguity_distance_m;
  verification.ambiguity_yaw_rad = global_params_.ambiguity_yaw_rad;
  // A prior-restricted search must also end inside its prior: the candidate
  // filter only gates the descriptor yaw seed, the sweep and GICP do not. Not
  // applied when SUSPECT deliberately appends unrestricted candidates.
  const bool local_only = job.mode == GlobalMode::kSpawnPrior ||
    job.mode == GlobalMode::kLostLocal ||
    (job.mode == GlobalMode::kSuspectLocal &&
    global_params_.suspect_global_fallback_candidates == 0);
  if (job.prior && local_only) {
    verification.pose_prior = job.prior;
    verification.pose_prior_yaw_gate_sigmas = global_params_.search.yaw_gate_sigmas;
    verification.pose_prior_min_yaw_gate = 2.0 * sectorWidth(bundle.params.num_sectors);
  }

  const VerificationResult verdict = verifyCandidates(
    candidates, verification, evaluator, [this] {return global_stop_.load();});
  out.hypotheses = verdict.runs();
  for (int i = 0; i < verdict.runs(); ++i) {
    const HypothesisRecord & record = verdict.records[static_cast<std::size_t>(i)];
    const Candidate & c = candidates[static_cast<std::size_t>(record.candidate_index)];
    RCLCPP_DEBUG(
      this->get_logger(),
      "global hypothesis %d: kf=%d (%.2f, %.2f) yaw_guess=%.1fdeg -> acceptable=%d "
      "mean_error=%.4f inliers=%zu/%zu pose=(%.2f, %.2f, %.1fdeg)",
      i, c.keyframe_id, c.xy.x(), c.xy.y(), record.yaw_guess * kRadToDeg,
      record.outcome.acceptable, record.outcome.mean_error, record.outcome.inliers,
      source->size(), record.outcome.map_to_base.x, record.outcome.map_to_base.y,
      record.outcome.map_to_base.yaw * kRadToDeg);
  }
  switch (verdict.verdict) {
    case VerificationVerdict::kAccepted: {
        const HypothesisRecord & best = verdict.records[static_cast<std::size_t>(verdict.best_index)];
        out.outcome = GlobalOutcome::kAccepted;
        out.candidate = candidates[static_cast<std::size_t>(best.candidate_index)];
        out.map_to_base = best.outcome.map_to_base;
        out.mean_error = best.outcome.mean_error;
        out.eval = evals[static_cast<std::size_t>(verdict.best_index)];
        break;
      }
    case VerificationVerdict::kAmbiguous: {
        const HypothesisRecord & a = verdict.records[static_cast<std::size_t>(verdict.best_index)];
        const HypothesisRecord & b = verdict.records[static_cast<std::size_t>(verdict.second_index)];
        out.outcome = GlobalOutcome::kAmbiguous;
        out.pose_a = a.outcome.map_to_base;
        out.pose_b = b.outcome.map_to_base;
        out.error_a = a.outcome.mean_error;
        out.error_b = b.outcome.mean_error;
        break;
      }
    case VerificationVerdict::kAboveMaxError: {
        const HypothesisRecord & best = verdict.records[static_cast<std::size_t>(verdict.best_index)];
        out.outcome = GlobalOutcome::kAboveMaxError;
        out.pose_a = best.outcome.map_to_base;
        out.error_a = best.outcome.mean_error;
        out.candidate = candidates[static_cast<std::size_t>(best.candidate_index)];
        break;
      }
    case VerificationVerdict::kNoValidHypothesis:
      out.outcome = GlobalOutcome::kNoValidHypothesis;
      break;
    case VerificationVerdict::kNoCandidates:
      out.outcome = GlobalOutcome::kNoCandidates;
      break;
    case VerificationVerdict::kAborted:
      out.outcome = GlobalOutcome::kAborted;
      break;
  }
  out.elapsed_s = elapsed();
  return out;
}

}  // namespace small_gicp_relocalization

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(small_gicp_relocalization::SmallGicpRelocalizationNode)
