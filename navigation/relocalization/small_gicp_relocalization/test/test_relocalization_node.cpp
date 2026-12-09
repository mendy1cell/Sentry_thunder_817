// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.
// Modified 2026 Thunder Team

// Node-level regression tests for the 3-DoF relocalization node. They run the
// real node against a small synthetic prior map and a fake LIO (static
// odom->base_link, synthetic registered cloud), so the seed handling, TF
// failure handling, map->odom stamping and spawn prior are exercised end to
// end rather than through the pure helpers only. The state machine tests drive
// the fake LIO (odom->base_link published at 50 Hz) through restarts and
// velocity faults and follow /localization/state and /localization/pose_trusted.
// The global relocalization tests (map_bundle) use a second fixture with a
// bundle generated from the same synthetic map points.

#include <unistd.h>

#include <cstdarg>
#include <cstdio>
#include <mutex>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <future>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <regex>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "pcl/io/pcd_io.h"
#include "pcl_conversions/pcl_conversions.h"
#include "rclcpp/rclcpp.hpp"
#include "rcutils/logging.h"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "small_gicp_relocalization/bundle_builder.hpp"
#include "small_gicp_relocalization/map_bundle.hpp"
#include "small_gicp_relocalization/small_gicp_relocalization.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "thunder_interfaces/msg/reloc_jump_event.hpp"

namespace small_gicp_relocalization
{
namespace
{

using namespace std::chrono_literals;

constexpr const char * kCloudTopic = "/reloc_test/cloud";
constexpr const char * kSeedTopic = "/reloc_test/seed";
constexpr const char * kStatusTopic = "/reloc_test/status";
constexpr const char * kTrustedTopic = "/reloc_test/pose_trusted";
constexpr const char * kStateTopic = "/reloc_test/state";
constexpr const char * kOdometryTopic = "/reloc_test/odometry";
constexpr const char * kRelocJumpTopic = "/reloc_test/reloc_jump";

Eigen::Isometry3d planar(double x, double y, double yaw)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() << x, y, 0.0;
  pose.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return pose;
}

double yawOf(const Eigen::Isometry3d & pose)
{
  return std::atan2(pose.rotation()(1, 0), pose.rotation()(0, 0));
}

struct Wall
{
  double x0;
  double y0;
  double x1;
  double y1;
};

// Wall columns (2 m high, one point every `spacing` m along the wall and every
// 0.1 m in height).
pcl::PointCloud<pcl::PointXYZ> makeWallCloud(const std::vector<Wall> & walls, double spacing = 0.1)
{
  pcl::PointCloud<pcl::PointXYZ> map;
  for (const Wall & wall : walls) {
    const double length = std::hypot(wall.x1 - wall.x0, wall.y1 - wall.y0);
    const int steps = static_cast<int>(length / spacing);
    for (int i = 0; i <= steps; ++i) {
      const double t = static_cast<double>(i) / steps;
      for (int k = 0; k <= 20; ++k) {
        map.push_back(
          pcl::PointXYZ(
            static_cast<float>(wall.x0 + t * (wall.x1 - wall.x0)),
            static_cast<float>(wall.y0 + t * (wall.y1 - wall.y0)), static_cast<float>(0.1 * k)));
      }
    }
  }
  return map;
}

// 12 x 8 m room with an interior L-shaped partition, walls 2 m high. Not
// symmetric, so x, y and yaw are all observable.
std::vector<Wall> asymmetricWalls()
{
  return {
    {0.0, 0.0, 12.0, 0.0}, {12.0, 0.0, 12.0, 8.0}, {12.0, 8.0, 0.0, 8.0}, {0.0, 8.0, 0.0, 0.0},
    {4.0, 0.0, 4.0, 4.0}, {4.0, 4.0, 7.0, 4.0}};
}

// A room that is invariant under a 180 degree rotation about (6, 4), like the
// two halves of a RoboMaster arena: a robot at p with heading h sees exactly
// what a robot at (12, 8) - p with heading h + pi sees. Built from half of the
// walls and their point reflection. The walls are off the 0.25 m voxel grid
// and the sampling is chosen so that no point is on a voxel boundary: then the
// voxel filter of the registration keeps the mirror symmetry too (else the
// twin place would align up to 40 % worse for no reason but sampling).
std::vector<Wall> symmetricHalfWalls()
{
  return {
    {0.1, 0.1, 11.9, 0.1}, {0.1, 0.1, 0.1, 7.9}, {4.1, 0.1, 4.1, 4.1}, {4.1, 4.1, 7.1, 4.1}};
}

std::vector<Wall> pointSymmetricWalls()
{
  std::vector<Wall> walls = symmetricHalfWalls();
  for (const Wall & w : symmetricHalfWalls()) {
    walls.push_back({12.0 - w.x0, 8.0 - w.y0, 12.0 - w.x1, 8.0 - w.y1});
  }
  return walls;
}

bool onVoxelBoundary(double v)
{
  const double cells = v / 0.25;
  return std::abs(cells - std::round(cells)) < 1e-4;
}

pcl::PointCloud<pcl::PointXYZ> makePointSymmetricCloud()
{
  for (double spacing = 0.1; spacing < 0.2; spacing += 0.0013) {
    const pcl::PointCloud<pcl::PointXYZ> half = makeWallCloud(symmetricHalfWalls(), spacing);
    pcl::PointCloud<pcl::PointXYZ> full = half;
    for (const auto & p : half.points) {
      full.push_back(pcl::PointXYZ(12.0F - p.x, 8.0F - p.y, p.z));
    }
    const bool clean = std::none_of(
      full.points.begin(), full.points.end(), [](const pcl::PointXYZ & p) {
        return onVoxelBoundary(p.x) || onVoxelBoundary(p.y);
      });
    if (clean) {
      return full;
    }
  }
  ADD_FAILURE() << "no wall sampling avoids the voxel boundaries";
  return {};
}

pcl::PointCloud<pcl::PointXYZ> makeMap()
{
  return makeWallCloud(asymmetricWalls());
}

// True when the segment a-b properly crosses c-d.
bool segmentsCross(
  const Eigen::Vector2d & a, const Eigen::Vector2d & b, const Eigen::Vector2d & c,
  const Eigen::Vector2d & d)
{
  const auto cross = [](const Eigen::Vector2d & u, const Eigen::Vector2d & v) {
      return u.x() * v.y() - u.y() * v.x();
    };
  const double d1 = cross(b - a, c - a);
  const double d2 = cross(b - a, d - a);
  const double d3 = cross(d - c, a - c);
  const double d4 = cross(d - c, b - c);
  return ((d1 > 0.0) != (d2 > 0.0)) && ((d3 > 0.0) != (d4 > 0.0)) && d1 != 0.0 && d2 != 0.0 &&
         d3 != 0.0 && d4 != 0.0;
}

// The wall points a lidar at `position` sees: the line of sight of a point
// (stopped 3 cm short of it) must not cross any wall.
pcl::PointCloud<pcl::PointXYZ> visibleFrom(
  const pcl::PointCloud<pcl::PointXYZ> & map, const std::vector<Wall> & walls,
  const Eigen::Vector2d & position)
{
  pcl::PointCloud<pcl::PointXYZ> visible;
  for (const auto & p : map.points) {
    const Eigen::Vector2d target(p.x, p.y);
    const Eigen::Vector2d delta = target - position;
    const double range = delta.norm();
    if (range < 0.05) {
      continue;
    }
    const Eigen::Vector2d end = position + delta * (1.0 - 0.03 / range);
    bool blocked = false;
    for (const Wall & wall : walls) {
      if (segmentsCross(
          position, end, Eigen::Vector2d(wall.x0, wall.y0), Eigen::Vector2d(wall.x1, wall.y1)))
      {
        blocked = true;
        break;
      }
    }
    if (!blocked) {
      visible.push_back(p);
    }
  }
  return visible;
}

class RelocalizationNodeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char tmpl[] = "/tmp/small_gicp_reloc_test_XXXXXX";
    ASSERT_NE(mkdtemp(tmpl), nullptr);
    tmp_dir_ = tmpl;
    map_ = makeMap();
    pcd_path_ = tmp_dir_ + "/map.pcd";
    ASSERT_EQ(pcl::io::savePCDFileBinary(pcd_path_, map_), 0);

    helper_ = std::make_shared<rclcpp::Node>("reloc_test_helper");
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(helper_->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, helper_, false);
    cloud_pub_ = helper_->create_publisher<sensor_msgs::msg::PointCloud2>(
      kCloudTopic, rclcpp::SensorDataQoS());
    seed_pub_ = helper_->create_publisher<geometry_msgs::msg::TransformStamped>(kSeedTopic, 10);
    status_sub_ = helper_->create_subscription<std_msgs::msg::Bool>(
      kStatusTopic, 10, [this](const std_msgs::msg::Bool::SharedPtr msg) {
        (msg->data ? status_true_ : status_false_)++;
      });
    initial_pose_pub_ = helper_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "initialpose", 10);
    trusted_sub_ = helper_->create_subscription<std_msgs::msg::Bool>(
      kTrustedTopic, rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        if (trusted_log_.empty() || trusted_log_.back() != msg->data) {
          trusted_log_.push_back(msg->data);
        }
      });
    state_sub_ = helper_->create_subscription<std_msgs::msg::String>(
      kStateTopic, 10, [this](const std_msgs::msg::String::SharedPtr msg) {
        last_state_message_ = msg->data;
        state_messages_.push_back(msg->data);
        const std::string name = msg->data.substr(0, msg->data.find(':'));
        if (state_log_.empty() || state_log_.back() != name) {
          state_log_.push_back(name);
        }
      });
    odom_pub_ = helper_->create_publisher<nav_msgs::msg::Odometry>(
      kOdometryTopic, rclcpp::SensorDataQoS());
    reloc_jump_sub_ = helper_->create_subscription<thunder_interfaces::msg::RelocJumpEvent>(
      kRelocJumpTopic, 10, [this](const thunder_interfaces::msg::RelocJumpEvent::SharedPtr msg) {
        jump_events_.push_back(*msg);
      });
    tf_raw_sub_ = helper_->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", 100, [this](const tf2_msgs::msg::TFMessage::SharedPtr msg) {
        for (const auto & tf : msg->transforms) {
          if (tf.header.frame_id == "map" && tf.child_frame_id == "odom") {
            map_odom_tfs_.push_back(tf);
          }
        }
      });
    executor_.add_node(helper_);
  }

  void TearDown() override
  {
    static_broadcaster_.reset();
    lio_broadcaster_.reset();
    executor_.remove_node(helper_);
    if (node_) {
      executor_.remove_node(node_);
    }
    node_.reset();
    tf_listener_.reset();
    helper_.reset();
    std::error_code ec;
    std::filesystem::remove_all(tmp_dir_, ec);
  }

  void startNode(std::vector<rclcpp::Parameter> extra = {})
  {
    std::vector<rclcpp::Parameter> params{
      {"prior_pcd_file", pcd_path_},
      {"input_cloud_topic", kCloudTopic},
      {"seed_topic", kSeedTopic},
      {"status_topic", kStatusTopic},
      {"pose_trusted_topic", kTrustedTopic},
      {"state_topic", kStateTopic},
      {"odometry_topic", kOdometryTopic},
      {"reloc_jump_topic", kRelocJumpTopic},
      {"publish_status", true},
      {"robot_base_frame", "base_link"},
      {"constrain_to_ground", true},
      {"num_threads", 2},
      {"num_neighbors", 10},
      {"min_registration_inliers", 100},
      {"max_registration_mean_error", 0.5},
    };
    params.insert(params.end(), extra.begin(), extra.end());
    node_ = std::make_shared<SmallGicpRelocalizationNode>(
      rclcpp::NodeOptions().parameter_overrides(params));
    executor_.add_node(node_);
  }

  // Fake LIO: odom->base_link = identity, available for any query time.
  void publishOdomToBase()
  {
    static_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(helper_);
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = helper_->now();
    tf.header.frame_id = "odom";
    tf.child_frame_id = "base_link";
    tf.transform.rotation.w = 1.0;
    static_broadcaster_->sendTransform(tf);
  }

  // Fake LIO with a moving odom->base_link: published at 50 Hz from spinUntil()
  // with the current odom_to_base_. The registered cloud is stamped with the
  // newest published odom->base stamp so the grounded TF lookup at scan time
  // succeeds.
  void startDynamicLio(const Eigen::Isometry3d & odom_to_base)
  {
    dynamic_lio_ = true;
    odom_to_base_ = odom_to_base;
    lio_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(helper_);
    publishDynamicOdomToBase();
  }

  void publishDynamicOdomToBase()
  {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = helper_->now();
    tf.header.frame_id = "odom";
    tf.child_frame_id = "base_link";
    tf.transform = tf2::eigenToTransform(odom_to_base_).transform;
    last_lio_stamp_ = tf.header.stamp;
    lio_broadcaster_->sendTransform(tf);
  }

  void publishOdometry(
    const Eigen::Isometry3d & odom_to_base, const builtin_interfaces::msg::Time & stamp)
  {
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "odom";
    msg.child_frame_id = "base_link";
    const Eigen::Vector3d t = odom_to_base.translation();
    const Eigen::Quaterniond q(odom_to_base.rotation());
    msg.pose.pose.position.x = t.x();
    msg.pose.pose.position.y = t.y();
    msg.pose.pose.position.z = t.z();
    msg.pose.pose.orientation.x = q.x();
    msg.pose.pose.orientation.y = q.y();
    msg.pose.pose.orientation.z = q.z();
    msg.pose.pose.orientation.w = q.w();
    odom_pub_->publish(msg);
  }

  // The robot sees the map from `map_to_odom`: p_odom = map_to_odom^-1 * p_map.
  // The cloud stamp is deliberately old so it can be told apart from now().
  void publishCloud()
  {
    const Eigen::Isometry3d odom_to_map = world_map_to_odom_.inverse();
    pcl::PointCloud<pcl::PointXYZ> cloud;
    const pcl::PointCloud<pcl::PointXYZ> source = scan_source_ ? scan_source_() : map_;
    for (const auto & p : source.points) {
      if (cloud_filter_ && !cloud_filter_(p)) {
        continue;
      }
      const Eigen::Vector3d q = odom_to_map * Eigen::Vector3d(p.x, p.y, p.z);
      cloud.push_back(
        pcl::PointXYZ(static_cast<float>(q.x()), static_cast<float>(q.y()),
        static_cast<float>(q.z())));
    }
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(cloud, msg);
    msg.header.frame_id = "odom";
    msg.header.stamp = dynamic_lio_ ?
      last_lio_stamp_ : builtin_interfaces::msg::Time(helper_->now() - rclcpp::Duration(10, 0));
    cloud_pub_->publish(msg);
  }

  void publishSeed(const Eigen::Isometry3d & map_to_odom)
  {
    geometry_msgs::msg::TransformStamped msg;
    msg.header.stamp = helper_->now();
    msg.header.frame_id = "map";
    msg.child_frame_id = "odom";
    msg.transform = tf2::eigenToTransform(map_to_odom).transform;
    seed_pub_->publish(msg);
  }

  template<typename Predicate>
  bool spinUntil(Predicate predicate, std::chrono::milliseconds timeout)
  {
    const auto start = std::chrono::steady_clock::now();
    auto last_cloud = start - 1s;
    auto last_odom = start - 1s;
    while (std::chrono::steady_clock::now() - start < timeout) {
      if (dynamic_lio_ && std::chrono::steady_clock::now() - last_odom >= 20ms) {
        publishDynamicOdomToBase();
        last_odom = std::chrono::steady_clock::now();
      }
      if (cloud_enabled_ && std::chrono::steady_clock::now() - last_cloud >= 100ms) {
        publishCloud();
        last_cloud = std::chrono::steady_clock::now();
      }
      executor_.spin_some(10ms);
      if (sample_map_odom_) {
        sampleMapOdomStamp();
      }
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(5ms);
    }
    return predicate();
  }

  // Publication stamps (node clock) of the distinct map->odom transforms seen.
  void sampleMapOdomStamp()
  {
    const auto tf = lookupMapToOdom();
    if (!tf) {
      return;
    }
    const double stamp = rclcpp::Time(tf->header.stamp).seconds();
    if (map_odom_stamps_.empty() || stamp > map_odom_stamps_.back()) {
      map_odom_stamps_.push_back(stamp);
    }
  }

  std::optional<geometry_msgs::msg::TransformStamped> lookupMapToOdom()
  {
    try {
      return tf_buffer_->lookupTransform("map", "odom", tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  bool mapToOdomNear(const Eigen::Isometry3d & expected)
  {
    const auto tf = lookupMapToOdom();
    if (!tf) {
      return false;
    }
    const Eigen::Isometry3d actual = tf2::transformToEigen(tf->transform);
    const Eigen::Isometry3d error = expected.inverse() * actual;
    return error.translation().head<2>().norm() < 0.05 && std::abs(yawOf(error)) < 0.02;
  }

  void publishInitialPose(const Eigen::Isometry3d & map_to_base)
  {
    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.stamp = helper_->now();
    msg.header.frame_id = "map";
    const Eigen::Quaterniond q(map_to_base.rotation());
    msg.pose.pose.position.x = map_to_base.translation().x();
    msg.pose.pose.position.y = map_to_base.translation().y();
    msg.pose.pose.position.z = map_to_base.translation().z();
    msg.pose.pose.orientation.x = q.x();
    msg.pose.pose.orientation.y = q.y();
    msg.pose.pose.orientation.z = q.z();
    msg.pose.pose.orientation.w = q.w();
    initial_pose_pub_->publish(msg);
  }

  // Distance [m] between map->base (latest TF chain) and `expected`; infinity
  // if the chain is not available.
  double mapToBaseDistance(const Eigen::Isometry3d & expected)
  {
    try {
      const auto tf = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
      const Eigen::Isometry3d actual = tf2::transformToEigen(tf.transform);
      return (actual.translation().head<2>() - expected.translation().head<2>()).norm();
    } catch (const tf2::TransformException &) {
      return std::numeric_limits<double>::infinity();
    }
  }

  bool stateIs(const std::string & name) const
  {
    return !state_log_.empty() && state_log_.back() == name;
  }

  bool sawState(const std::string & name) const
  {
    return std::find(state_log_.begin(), state_log_.end(), name) != state_log_.end();
  }

  bool sawStateMessage(const std::string & needle) const
  {
    return std::any_of(
      state_messages_.begin(), state_messages_.end(),
      [&needle](const std::string & m) {return m.find(needle) != std::string::npos;});
  }

  // State names seen so far without the transient OBS_DEGRADED: a registration
  // cycle that runs between a fake-LIO event and its detection (<= 100 ms) can
  // legitimately report one weak observation.
  std::vector<std::string> statesWithoutDegraded() const
  {
    std::vector<std::string> out;
    for (const auto & name : state_log_) {
      if (name != "OBS_DEGRADED") {
        out.push_back(name);
      }
    }
    return out;
  }

  std::string tmp_dir_;
  std::string pcd_path_;
  pcl::PointCloud<pcl::PointXYZ> map_;
  Eigen::Isometry3d world_map_to_odom_{Eigen::Isometry3d::Identity()};
  bool cloud_enabled_{true};
  bool dynamic_lio_{false};
  Eigen::Isometry3d odom_to_base_{Eigen::Isometry3d::Identity()};
  builtin_interfaces::msg::Time last_lio_stamp_;
  // Drops map points from the synthetic scan (limited field of view).
  std::function<bool(const pcl::PointXYZ &)> cloud_filter_;
  // Replaces the whole map as the scan source (e.g. with the visible part).
  std::function<pcl::PointCloud<pcl::PointXYZ>()> scan_source_;
  bool sample_map_odom_{false};
  std::vector<double> map_odom_stamps_;
  std::vector<bool> trusted_log_;
  std::vector<std::string> state_log_;
  std::vector<std::string> state_messages_;
  std::string last_state_message_;
  int status_true_{0};
  int status_false_{0};

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<rclcpp::Node> helper_;
  std::shared_ptr<SmallGicpRelocalizationNode> node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> lio_broadcaster_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr trusted_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr seed_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr status_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<thunder_interfaces::msg::RelocJumpEvent>::SharedPtr reloc_jump_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_raw_sub_;
  std::vector<thunder_interfaces::msg::RelocJumpEvent> jump_events_;
  std::vector<geometry_msgs::msg::TransformStamped> map_odom_tfs_;
};

// Bug 3 / 5: the planarity gates, the seed budget and the spawn prior are ROS
// parameters with the documented defaults.
TEST_F(RelocalizationNodeTest, DeclaresPlanarityGateSeedBudgetAndSpawnPriorParams)
{
  startNode();
  EXPECT_DOUBLE_EQ(node_->get_parameter("max_ground_height_error").as_double(), 0.05);
  EXPECT_DOUBLE_EQ(node_->get_parameter("max_ground_tilt_rad").as_double(), 0.08726646259971647);
  EXPECT_EQ(node_->get_parameter("seed_max_attempts").as_int(), 5);
  EXPECT_FALSE(node_->get_parameter("spawn_prior.enabled").as_bool());
  EXPECT_EQ(node_->get_parameter("spawn_prior.side").as_string(), "red");
  EXPECT_EQ(node_->get_parameter("spawn_prior.red").as_double_array(),
    (std::vector<double>{0.0, 0.0, 0.0}));
  EXPECT_EQ(node_->get_parameter("spawn_prior.blue").as_double_array(),
    (std::vector<double>{0.0, 0.0, 0.0}));
}

TEST_F(RelocalizationNodeTest, PlanarityGateParamsAreOverridable)
{
  startNode({{"max_ground_height_error", 0.2}, {"max_ground_tilt_rad", 0.3}});
  EXPECT_DOUBLE_EQ(node_->get_parameter("max_ground_height_error").as_double(), 0.2);
  EXPECT_DOUBLE_EQ(node_->get_parameter("max_ground_tilt_rad").as_double(), 0.3);
}

TEST_F(RelocalizationNodeTest, RejectsInvalidNewParams)
{
  EXPECT_THROW(startNode({{"seed_max_attempts", 0}}), std::invalid_argument);
  EXPECT_THROW(startNode({{"max_ground_height_error", -1.0}}), std::invalid_argument);
  EXPECT_THROW(startNode({{"max_ground_tilt_rad", 0.0}}), std::invalid_argument);
  EXPECT_THROW(
    startNode({{"spawn_prior.enabled", true}, {"spawn_prior.side", "green"}}),
    std::invalid_argument);
  EXPECT_THROW(
    startNode({{"spawn_prior.enabled", true}, {"spawn_prior.red", std::vector<double>{1.0}}}),
    std::invalid_argument);
}

// Bug 1: after a first accepted result, a new seed must still be honoured.
TEST_F(RelocalizationNodeTest, SeedOverridesLastAcceptedResult)
{
  startNode();
  publishOdomToBase();

  // First alignment: identity, matches the configured init_pose.
  ASSERT_TRUE(spinUntil([&] {return mapToOdomNear(planar(0.0, 0.0, 0.0));}, 15s));

  // The robot is "kidnapped" 4.3 m / 0.3 rad away. The old accepted result is
  // useless as a guess; only the seed explains the new cloud.
  const Eigen::Isometry3d moved = planar(4.0, 1.5, 0.3);
  world_map_to_odom_ = moved;
  ASSERT_TRUE(spinUntil([&] {return seed_pub_->get_subscription_count() > 0;}, 5s));
  publishSeed(moved);

  EXPECT_TRUE(spinUntil([&] {return mapToOdomNear(moved);}, 15s));
}

// Bug 2: a missing odom->base TF must be reported (status=false) and must not
// eat the pending seed.
TEST_F(RelocalizationNodeTest, TfLookupFailureIsReportedAndKeepsSeed)
{
  startNode();
  const Eigen::Isometry3d moved = planar(4.0, 1.5, 0.3);
  world_map_to_odom_ = moved;
  ASSERT_TRUE(spinUntil([&] {return seed_pub_->get_subscription_count() > 0;}, 5s));
  publishSeed(moved);  // exactly once

  // No odom->base_link yet: every cycle fails the TF lookup.
  EXPECT_TRUE(spinUntil([&] {return status_false_ >= 2;}, 10s));
  EXPECT_EQ(status_true_, 0);
  EXPECT_FALSE(lookupMapToOdom().has_value());

  // TF shows up: the seed from before the failures is still used. Without it
  // the 4.3 m offset is outside the correction limits of init_pose.
  publishOdomToBase();
  EXPECT_TRUE(spinUntil([&] {return mapToOdomNear(moved);}, 15s));
}

// Bug 4: map->odom is stamped with the node clock, not the (frozen) scan time.
TEST_F(RelocalizationNodeTest, MapToOdomStampFollowsNodeClockAfterCloudStops)
{
  startNode();
  publishOdomToBase();
  ASSERT_TRUE(spinUntil([&] {return mapToOdomNear(planar(0.0, 0.0, 0.0));}, 15s));

  cloud_enabled_ = false;  // LIO / cloud stops; scan time freezes (and is 10 s old)
  spinUntil([] {return false;}, 1000ms);
  const auto first = lookupMapToOdom();
  ASSERT_TRUE(first.has_value());
  const double age = (helper_->now() - rclcpp::Time(first->header.stamp)).seconds();
  EXPECT_LT(std::abs(age), 0.3);

  spinUntil([] {return false;}, 500ms);
  const auto second = lookupMapToOdom();
  ASSERT_TRUE(second.has_value());
  EXPECT_GT(rclcpp::Time(second->header.stamp), rclcpp::Time(first->header.stamp));
}

// Bug 5: the spawn prior of the configured side seeds the first alignment.
TEST_F(RelocalizationNodeTest, SpawnPriorSeedsFirstAlignment)
{
  startNode({
      {"spawn_prior.enabled", true},
      {"spawn_prior.side", "blue"},
      {"spawn_prior.red", std::vector<double>{7.0, 6.0, 1.0}},
      {"spawn_prior.blue", std::vector<double>{3.0, 1.0, 0.0}},
    });
  publishOdomToBase();  // base_link == odom, so map->odom == spawn pose
  world_map_to_odom_ = planar(3.0, 1.0, 0.0);

  EXPECT_TRUE(spinUntil([&] {return mapToOdomNear(planar(3.0, 1.0, 0.0));}, 15s));
}

// Without the prior the same 3.2 m offset is outside init_pose's correction
// limits, so the node must not report map->odom at the true pose.
TEST_F(RelocalizationNodeTest, SpawnPriorDisabledByDefault)
{
  startNode();
  publishOdomToBase();
  world_map_to_odom_ = planar(3.0, 1.0, 0.0);

  EXPECT_FALSE(spinUntil([&] {return mapToOdomNear(planar(3.0, 1.0, 0.0));}, 4s));
}

// ---------------------------------------------------------------------------
// State machine / LIO health wiring.
// ---------------------------------------------------------------------------

TEST_F(RelocalizationNodeTest, DeclaresComponentParamsWithComponentDefaults)
{
  startNode();
  EXPECT_DOUBLE_EQ(node_->get_parameter("observability.information_scale").as_double(), 0.1);
  EXPECT_DOUBLE_EQ(node_->get_parameter("observability.min_sigma_xy").as_double(), 0.02);
  EXPECT_DOUBLE_EQ(
    node_->get_parameter("observability.translation_information_threshold").as_double(), 100.0);
  EXPECT_DOUBLE_EQ(node_->get_parameter("estimator.q_xy_per_m").as_double(), 1e-4);
  EXPECT_DOUBLE_EQ(node_->get_parameter("estimator.nis_tail_probability").as_double(), 1e-3);
  EXPECT_DOUBLE_EQ(
    node_->get_parameter("estimator.max_correction_translation_m").as_double(), 1.5);
  EXPECT_EQ(node_->get_parameter("state_machine.conflicts_before_suspect").as_int(), 7);
  EXPECT_EQ(node_->get_parameter("state_machine.suspect_failures_before_lost").as_int(), 6);
  EXPECT_DOUBLE_EQ(node_->get_parameter("lio_health.max_linear_speed").as_double(), 6.0);
  EXPECT_EQ(node_->get_parameter("lio_health.velocity_confirm_samples").as_int(), 2);
  EXPECT_DOUBLE_EQ(node_->get_parameter("lio_health.stale_timeout_s").as_double(), 1.0);
}

TEST_F(RelocalizationNodeTest, RejectsInvalidComponentParams)
{
  EXPECT_THROW(startNode({{"observability.information_scale", 0.0}}), std::invalid_argument);
  EXPECT_THROW(startNode({{"observability.min_sigma_yaw", -0.1}}), std::invalid_argument);
  EXPECT_THROW(startNode({{"estimator.nis_tail_probability", 1.0}}), std::invalid_argument);
  EXPECT_THROW(startNode({{"estimator.q_xy_per_s", -1.0}}), std::invalid_argument);
  EXPECT_THROW(startNode({{"state_machine.conflicts_before_suspect", 0}}), std::invalid_argument);
  EXPECT_THROW(
    startNode({{"state_machine.suspect_failures_before_lost", 0}}), std::invalid_argument);
  EXPECT_THROW(startNode({{"lio_health.max_linear_speed", 0.0}}), std::invalid_argument);
  EXPECT_THROW(startNode({{"lio_health.velocity_confirm_samples", 0}}), std::invalid_argument);
  EXPECT_THROW(startNode({{"pose_trusted_topic", ""}}), std::invalid_argument);
}

// Spawn prior -> NORMAL: pose_trusted turns true, map->odom is published and
// the state topic follows INITIALIZING -> NORMAL.
TEST_F(RelocalizationNodeTest, StartupWithSpawnPriorReachesNormalAndTrusted)
{
  startNode({
      {"spawn_prior.enabled", true},
      {"spawn_prior.side", "blue"},
      {"spawn_prior.blue", std::vector<double>{3.0, 1.0, 0.0}},
    });
  publishOdomToBase();
  world_map_to_odom_ = planar(3.0, 1.0, 0.0);

  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(world_map_to_odom_);}, 15s));
  spinUntil([&] {return trusted_log_.size() >= 2;}, 3s);
  EXPECT_EQ(trusted_log_, (std::vector<bool>{false, true}));
  EXPECT_EQ(state_log_, (std::vector<std::string>{"INITIALIZING", "NORMAL"}));
  EXPECT_NE(last_state_message_.find("NORMAL: "), std::string::npos);
}

// Phase-0 regression through the state machine: a 5 m operator correction
// while NORMAL is a seed, not an observation, so the innovation gate does not
// apply and the estimator is re-initialized.
TEST_F(RelocalizationNodeTest, OperatorInitialPoseFarFromEstimateWhileNormalIsAccepted)
{
  startNode();
  publishOdomToBase();
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(planar(0, 0, 0));}, 15s));

  const Eigen::Isometry3d moved = planar(5.0, 2.0, 0.2);
  world_map_to_odom_ = moved;
  ASSERT_TRUE(spinUntil([&] {return initial_pose_pub_->get_subscription_count() > 0;}, 5s));
  publishInitialPose(moved);  // odom->base is identity: map->base == map->odom

  EXPECT_TRUE(spinUntil([&] {return mapToOdomNear(moved);}, 15s));
  EXPECT_TRUE(stateIs("NORMAL") || stateIs("OBS_DEGRADED"));
  EXPECT_FALSE(sawState("SUSPECT"));
  EXPECT_FALSE(sawState("LOST"));
}

// No flapping: stationary, perfect scans keep the state NORMAL for 20 cycles.
TEST_F(RelocalizationNodeTest, SteadyStateDoesNotFlap)
{
  startNode();
  publishOdomToBase();
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL");}, 15s));
  status_true_ = 0;
  ASSERT_TRUE(spinUntil([&] {return status_true_ >= 20;}, 30s));
  EXPECT_EQ(state_log_, (std::vector<std::string>{"INITIALIZING", "NORMAL"}));
  EXPECT_EQ(trusted_log_, (std::vector<bool>{false, true}));
  EXPECT_EQ(status_false_, 0);
  EXPECT_TRUE(mapToOdomNear(planar(0.0, 0.0, 0.0)));
}

// LIO restart (odom->base jumps back to the origin from > 1 m away) with a
// robot that did not move: LOST, pose_trusted false, then the internal restart
// seed (last trusted map->base) brings it back to NORMAL.
TEST_F(RelocalizationNodeTest, LioRestartGoesLostThenRecoversViaRestartSeed)
{
  const Eigen::Isometry3d map_to_odom = planar(1.0, 0.5, 0.1);
  const Eigen::Isometry3d odom_to_base = planar(3.0, 2.0, 0.3);
  const Eigen::Isometry3d map_to_base = map_to_odom * odom_to_base;
  startNode({
      {"spawn_prior.enabled", true},
      {"spawn_prior.red", std::vector<double>{
          map_to_base.translation().x(), map_to_base.translation().y(), yawOf(map_to_base)}},
    });
  startDynamicLio(odom_to_base);
  world_map_to_odom_ = map_to_odom;
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(map_to_odom);}, 15s));
  spinUntil([] {return false;}, 1000ms);

  // The LIO restarts at the robot's pose: new odom origin == base.
  odom_to_base_ = Eigen::Isometry3d::Identity();
  world_map_to_odom_ = map_to_base;
  ASSERT_TRUE(spinUntil([&] {return sawState("LOST");}, 5s));
  EXPECT_TRUE(spinUntil([&] {return sawState("LOST") && stateIs("NORMAL");}, 15s));
  EXPECT_TRUE(spinUntil([&] {return trusted_log_.size() >= 4;}, 3s));

  EXPECT_EQ(
    statesWithoutDegraded(),
    (std::vector<std::string>{"INITIALIZING", "NORMAL", "LOST", "NORMAL"}));
  EXPECT_EQ(trusted_log_, (std::vector<bool>{false, true, false, true}));
  EXPECT_TRUE(spinUntil([&] {return mapToOdomNear(map_to_base);}, 5s));
}

// Restart with a robot that was also moved: the restart seed is wrong, so the
// node stays LOST with map->base frozen at the last trusted pose while the LIO
// keeps moving, until the operator provides the true pose.
TEST_F(RelocalizationNodeTest, LostFreezesMapBaseUntilOperatorSeed)
{
  const Eigen::Isometry3d map_to_odom = planar(1.0, 0.5, 0.1);
  const Eigen::Isometry3d odom_to_base = planar(3.0, 2.0, 0.3);
  const Eigen::Isometry3d last_map_to_base = map_to_odom * odom_to_base;
  startNode({
      {"spawn_prior.enabled", true},
      {"spawn_prior.red", std::vector<double>{
          last_map_to_base.translation().x(), last_map_to_base.translation().y(),
          yawOf(last_map_to_base)}},
      {"seed_max_attempts", 2},
    });
  startDynamicLio(odom_to_base);
  world_map_to_odom_ = map_to_odom;
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(map_to_odom);}, 15s));
  spinUntil([] {return false;}, 1000ms);

  // Restart, and the robot is now 8 m away from where the LIO thinks.
  const Eigen::Isometry3d new_map_to_odom = planar(9.0, 6.0, 2.0);
  odom_to_base_ = Eigen::Isometry3d::Identity();
  world_map_to_odom_ = new_map_to_odom;
  ASSERT_TRUE(spinUntil([&] {return sawState("LOST");}, 5s));
  // Let the restart seed fail and be dropped.
  spinUntil([] {return false;}, 3000ms);
  ASSERT_TRUE(stateIs("LOST")) << last_state_message_;
  EXPECT_FALSE(trusted_log_.back());

  // The LIO drives 1 m away: map->base must not follow the odom drift.
  double max_distance = 0.0;
  for (int i = 1; i <= 40; ++i) {
    odom_to_base_ = planar(0.025 * i, 0.0, 0.0);
    spinUntil([] {return false;}, 50ms);
    max_distance = std::max(max_distance, mapToBaseDistance(last_map_to_base));
  }
  spinUntil([] {return false;}, 300ms);
  EXPECT_LT(max_distance, 0.2);
  EXPECT_LT(mapToBaseDistance(last_map_to_base), 0.05);
  EXPECT_TRUE(stateIs("LOST")) << last_state_message_;
  EXPECT_FALSE(trusted_log_.back());

  // Operator seed with the true pose.
  const Eigen::Isometry3d true_map_to_base = new_map_to_odom * odom_to_base_;
  publishInitialPose(true_map_to_base);
  EXPECT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(new_map_to_odom);}, 15s));
  EXPECT_TRUE(spinUntil([&] {return trusted_log_.size() >= 4;}, 3s));
  EXPECT_EQ(trusted_log_, (std::vector<bool>{false, true, false, true}));
  EXPECT_EQ(
    statesWithoutDegraded(),
    (std::vector<std::string>{"INITIALIZING", "NORMAL", "LOST", "NORMAL"}));
}

// A one-sample 3 m jump of odom->base is a velocity fault: NORMAL -> SUSPECT,
// map->odom is held, and the recovery registration from the last trusted
// map->odom (the scan is still consistent) brings the node back to NORMAL.
TEST_F(RelocalizationNodeTest, VelocityFaultGoesSuspectThenRecovers)
{
  const Eigen::Isometry3d map_to_odom = planar(1.0, 0.5, 0.1);
  const Eigen::Isometry3d odom_to_base = planar(3.0, 2.0, 0.3);
  const Eigen::Isometry3d map_to_base = map_to_odom * odom_to_base;
  startNode({
      {"spawn_prior.enabled", true},
      {"spawn_prior.red", std::vector<double>{
          map_to_base.translation().x(), map_to_base.translation().y(), yawOf(map_to_base)}},
    });
  startDynamicLio(odom_to_base);
  world_map_to_odom_ = map_to_odom;
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(map_to_odom);}, 15s));
  spinUntil([] {return false;}, 1000ms);

  odom_to_base_ = odom_to_base * planar(3.0, 0.0, 0.0);  // teleport
  ASSERT_TRUE(spinUntil([&] {return sawState("SUSPECT");}, 5s));
  // Output is held at the last trusted map->odom while SUSPECT.
  EXPECT_TRUE(mapToOdomNear(map_to_odom));
  EXPECT_TRUE(spinUntil([&] {return sawState("SUSPECT") && stateIs("NORMAL");}, 15s));
  EXPECT_TRUE(spinUntil([&] {return trusted_log_.size() >= 4;}, 3s));

  EXPECT_EQ(
    statesWithoutDegraded(),
    (std::vector<std::string>{"INITIALIZING", "NORMAL", "SUSPECT", "NORMAL"}));
  EXPECT_FALSE(sawState("LOST"));
  EXPECT_EQ(trusted_log_, (std::vector<bool>{false, true, false, true}));
  EXPECT_TRUE(mapToOdomNear(map_to_odom));
}

// A scan that sees only the two long parallel walls cannot constrain x. The
// observation is rank deficient: the node must not turn it into a conflict
// (SUSPECT / LOST) and the unobservable x of map->odom must not move, while
// the observable y follows the scan.
TEST_F(RelocalizationNodeTest, DegenerateCorridorScanDoesNotDragUnobservableAxis)
{
  startNode();
  publishOdomToBase();
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(planar(0, 0, 0));}, 15s));

  // Only the walls y = 0 and y = 8 are visible; the world shifts by (0.3, 0.1).
  cloud_filter_ = [](const pcl::PointXYZ & p) {
      return p.x > 0.5f && p.x < 11.5f && (p.y < 0.01f || p.y > 7.99f);
    };
  world_map_to_odom_ = planar(0.3, 0.1, 0.0);
  spinUntil([] {return false;}, 5000ms);

  EXPECT_FALSE(sawState("SUSPECT"));
  EXPECT_FALSE(sawState("LOST"));
  const auto tf = lookupMapToOdom();
  ASSERT_TRUE(tf.has_value());
  EXPECT_LT(std::abs(tf->transform.translation.x), 0.05) << "unobservable x was dragged";
  EXPECT_NEAR(tf->transform.translation.y, 0.1, 0.03) << "observable y did not follow the scan";
}

// Scans with too few inliers are weak, not evidence against the estimate: even
// with a map->odom that is 2.5 m wrong, a long run of them stays OBS_DEGRADED,
// never reaches SUSPECT and leaves the published map->odom alone.
TEST_F(RelocalizationNodeTest, LongRunOfWeakSparseScansStaysDegradedNeverSuspect)
{
  startNode();
  publishOdomToBase();
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(planar(0, 0, 0));}, 15s));

  // A sparse patch of wall (far fewer than 100 inliers). The registration
  // accumulates the recent scans, so let the dense ones flush out first.
  cloud_filter_ = [](const pcl::PointXYZ & p) {
      return p.y < 0.01f && p.x > 8.0f && p.x < 8.6f;
    };
  ASSERT_TRUE(spinUntil([&] {return sawState("OBS_DEGRADED");}, 5s));
  spinUntil([] {return false;}, 1500ms);
  // Then the world shifts by (2.5, 0.5) m along the wall: nothing to confirm
  // the estimate, nothing to contradict it.
  world_map_to_odom_ = planar(2.5, 0.5, 0.0);
  // Four times the time a mismatch needs to escalate (7 x 0.5 s).
  spinUntil([&] {return sawState("SUSPECT") || sawState("LOST");}, 14s);

  EXPECT_FALSE(sawState("SUSPECT"));
  EXPECT_FALSE(sawState("LOST"));
  EXPECT_TRUE(stateIs("OBS_DEGRADED")) << last_state_message_;
  EXPECT_EQ(trusted_log_, (std::vector<bool>{false, true}));
  EXPECT_FALSE(sawStateMessage("mismatch"));
  EXPECT_TRUE(mapToOdomNear(planar(0, 0, 0)));
}

// ---------------------------------------------------------------------------
// Global relocalization (map_bundle): Scan Context candidates verified by GICP.
// ---------------------------------------------------------------------------

// Captures the node's log lines (all severities) while it lives; the lines still go to the
// previous output handler.
class LogCapture
{
public:
  LogCapture()
  {
    active_ = this;
    previous_ = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(&LogCapture::handle);
  }

  ~LogCapture()
  {
    rcutils_logging_set_output_handler(previous_);
    active_ = nullptr;
  }

  LogCapture(const LogCapture &) = delete;
  LogCapture & operator=(const LogCapture &) = delete;

  bool contains(const std::string & needle) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::any_of(
      lines_.begin(), lines_.end(),
      [&needle](const std::string & line) {return line.find(needle) != std::string::npos;});
  }

private:
  static void handle(
    const rcutils_log_location_t * location, int severity, const char * name,
    rcutils_time_point_value_t timestamp, const char * format, va_list * args)
  {
    LogCapture * self = active_;
    if (self != nullptr) {
      char buffer[1024];
      va_list copy;
      va_copy(copy, *args);
      std::vsnprintf(buffer, sizeof(buffer), format, copy);
      va_end(copy);
      std::lock_guard<std::mutex> lock(self->mutex_);
      self->lines_.emplace_back(buffer);
    }
    if (self != nullptr && self->previous_ != nullptr) {
      self->previous_(location, severity, name, timestamp, format, args);
    }
  }

  static LogCapture * active_;
  rcutils_logging_output_handler_t previous_{nullptr};
  mutable std::mutex mutex_;
  std::vector<std::string> lines_;
};

LogCapture * LogCapture::active_ = nullptr;

// A synthetic world with its bundle (built once per test suite).
struct World
{
  std::vector<Wall> walls;
  pcl::PointCloud<pcl::PointXYZ> map;
  std::string bundle_dir;
  double bundle_seconds{0.0};
};

World buildWorld(
  const std::vector<Wall> & walls, const pcl::PointCloud<pcl::PointXYZ> & map,
  const std::string & root, const std::string & name)
{
  World world;
  world.walls = walls;
  world.map = map;
  const std::string pcd = root + "/" + name + ".pcd";
  EXPECT_EQ(pcl::io::savePCDFileBinary(pcd, world.map), 0);

  // The bundle comes from the map points plus a floor (the bundle builder
  // wants ground support under a keyframe).
  std::vector<Eigen::Vector3f> points;
  for (const auto & p : world.map.points) {
    points.emplace_back(p.x, p.y, p.z);
  }
  for (double x = 0.0; x <= 12.0; x += 0.25) {
    for (double y = 0.0; y <= 8.0; y += 0.25) {
      points.emplace_back(static_cast<float>(x), static_cast<float>(y), 0.0F);
    }
  }
  BundleBuildParams params;
  params.scan_context.num_rings = 30;
  params.scan_context.max_radius = 15.0;
  params.step = 0.5;
  params.clearance_radius = 0.3;
  params.ground_z = 0.0;
  const auto start = std::chrono::steady_clock::now();
  MapBundle bundle = generateBundleFromCloud(points, params);
  world.bundle_seconds =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  bundle.map_pcd_path = pcd;
  world.bundle_dir = root + "/" + name + "_bundle";
  saveMapBundle(bundle, world.bundle_dir);
  return world;
}

// The synthetic room fits a wall almost perfectly even from a wrong pose
// (mean error 0.04 against 0.002 on the truth), so the mean error limit is
// scaled down to put a kidnapped scan on the wrong side of it, as the 1.4 vs 0.5
// of the simulation did.
constexpr double kMismatchTestMaxMeanError = 0.02;
// Global acceptance stays below the tracking gate, as in the real setup
// (0.35 against 0.5); the true pose fits at ~0.002 in the synthetic room.
constexpr double kMismatchTestMaxAcceptMeanError = 0.015;

class GlobalRelocalizationNodeTest : public RelocalizationNodeTest
{
protected:
  static void SetUpTestSuite()
  {
    char tmpl[] = "/tmp/small_gicp_reloc_bundle_XXXXXX";
    ASSERT_NE(mkdtemp(tmpl), nullptr);
    suite_dir_ = tmpl;
    asymmetric_ = std::make_unique<World>(
      buildWorld(asymmetricWalls(), makeMap(), suite_dir_, "asymmetric"));
    symmetric_ = std::make_unique<World>(
      buildWorld(pointSymmetricWalls(), makePointSymmetricCloud(), suite_dir_, "symmetric"));
    std::cout << "[ INFO ] bundle generation: asymmetric " << asymmetric_->bundle_seconds
              << " s, symmetric " << symmetric_->bundle_seconds << " s" << std::endl;
  }

  static void TearDownTestSuite()
  {
    asymmetric_.reset();
    symmetric_.reset();
    std::error_code ec;
    std::filesystem::remove_all(suite_dir_, ec);
  }

  void SetUp() override
  {
    RelocalizationNodeTest::SetUp();
    relocalize_client_ = helper_->create_client<std_srvs::srv::Trigger>(
      "/small_gicp_relocalization/relocalize");
    useWorld(*asymmetric_);
  }

  void TearDown() override
  {
    relocalize_client_.reset();
    RelocalizationNodeTest::TearDown();
  }

  // Registration target, scan source and bundle of `world`.
  void useWorld(const World & world)
  {
    world_ = &world;
    map_ = world.map;
    ASSERT_EQ(pcl::io::savePCDFileBinary(pcd_path_, map_), 0);
    // The robot only sees what is not hidden by the walls.
    scan_source_ = [this] {
        return visibleFrom(map_, world_->walls, trueMapToBase().translation().head<2>());
      };
  }

  Eigen::Isometry3d trueMapToBase() const
  {
    return world_map_to_odom_ * (dynamic_lio_ ? odom_to_base_ : Eigen::Isometry3d::Identity());
  }

  void startGlobalNode(std::vector<rclcpp::Parameter> extra = {})
  {
    std::vector<rclcpp::Parameter> params{{"map_bundle", world_->bundle_dir}};
    params.insert(params.end(), extra.begin(), extra.end());
    startNode(params);
  }

  // Planar distance [m] and absolute yaw difference [rad] of map->base (TF
  // chain) to `expected`; infinity when the chain is missing.
  std::pair<double, double> mapToBaseError(const Eigen::Isometry3d & expected)
  {
    try {
      const auto tf = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
      const Eigen::Isometry3d actual = tf2::transformToEigen(tf.transform);
      const Eigen::Isometry3d error = expected.inverse() * actual;
      return {error.translation().head<2>().norm(), std::abs(yawOf(error))};
    } catch (const tf2::TransformException &) {
      return {std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()};
    }
  }

  bool baseNear(const Eigen::Isometry3d & expected)
  {
    const auto error = mapToBaseError(expected);
    return error.first < 0.15 && error.second < 3.0 * M_PI / 180.0;
  }

  // The pose chain follows the state: the new map->odom reaches the TF tree
  // with the next 20 Hz publication.
  bool settlesAt(const Eigen::Isometry3d & expected)
  {
    return spinUntil([&] {return baseNear(expected);}, 3s);
  }

  // "time=0.12s" of the accepted message.
  std::optional<double> acceptedSearchSeconds() const
  {
    static const std::regex pattern("global relocalization accepted.*time=([0-9.]+)s");
    for (const auto & message : state_messages_) {
      std::smatch match;
      if (std::regex_search(message, match, pattern)) {
        return std::stod(match[1].str());
      }
    }
    return std::nullopt;
  }

  std::shared_ptr<std_srvs::srv::Trigger::Response> callRelocalize()
  {
    if (!relocalize_client_->wait_for_service(5s)) {
      return nullptr;
    }
    auto result = relocalize_client_->async_send_request(
      std::make_shared<std_srvs::srv::Trigger::Request>());
    if (!spinUntil([&] {return result.future.wait_for(0s) == std::future_status::ready;}, 5s)) {
      return nullptr;
    }
    return result.future.get();
  }

  // The limits of the kidnap tests (the synthetic room fits a wrong place at 0.04 and the
  // true pose at 0.002), a short seed budget so that a wrong restart seed is dropped fast.
  std::vector<rclcpp::Parameter> lostTestParams(std::vector<rclcpp::Parameter> extra = {}) const
  {
    std::vector<rclcpp::Parameter> params{
      {"max_registration_mean_error", kMismatchTestMaxMeanError},
      {"global_reloc.max_accept_mean_error", kMismatchTestMaxAcceptMeanError},
      {"seed_max_attempts", 2},
    };
    params.insert(params.end(), extra.begin(), extra.end());
    return params;
  }

  // Starts the node and a fake LIO whose odom->base is `odom_to_base`, with the robot
  // truly at `start` (map frame); waits for NORMAL at that pose.
  void startNormalAt(
    const Eigen::Isometry3d & start, const Eigen::Isometry3d & odom_to_base,
    std::vector<rclcpp::Parameter> extra)
  {
    extra.emplace_back(
      "spawn_prior.enabled", true);
    extra.emplace_back(
      "spawn_prior.red", std::vector<double>{start.translation().x(), start.translation().y(),
        yawOf(start)});
    startGlobalNode(std::move(extra));
    startDynamicLio(odom_to_base);
    world_map_to_odom_ = start * odom_to_base.inverse();
    ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(world_map_to_odom_);},
      30s)) << last_state_message_;
    spinUntil([] {return false;}, 1000ms);
  }

  // The LIO restarts with the robot at `pose` (odom->base back to the origin).
  void restartLioAt(const Eigen::Isometry3d & pose)
  {
    odom_to_base_ = Eigen::Isometry3d::Identity();
    world_map_to_odom_ = pose;
  }

  static std::string suite_dir_;
  static std::unique_ptr<World> asymmetric_;
  static std::unique_ptr<World> symmetric_;
  const World * world_{nullptr};
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr relocalize_client_;
};

std::string GlobalRelocalizationNodeTest::suite_dir_;
std::unique_ptr<World> GlobalRelocalizationNodeTest::asymmetric_;
std::unique_ptr<World> GlobalRelocalizationNodeTest::symmetric_;

TEST_F(GlobalRelocalizationNodeTest, DeclaresGlobalRelocParamsWithDocumentedDefaults)
{
  startGlobalNode();
  const auto d = [this](const std::string & name) {
      return node_->get_parameter("global_reloc." + name).as_double();
    };
  const auto i = [this](const std::string & name) {
      return node_->get_parameter("global_reloc." + name).as_int();
    };
  EXPECT_EQ(node_->get_parameter("map_bundle").as_string(), world_->bundle_dir);
  EXPECT_DOUBLE_EQ(d("query_accumulation_s"), 1.0);
  EXPECT_DOUBLE_EQ(d("retry_period_s"), 2.0);
  EXPECT_DOUBLE_EQ(d("init_timeout_s"), 3.0);
  EXPECT_DOUBLE_EQ(d("spawn_prior_radius"), 3.0);
  EXPECT_DOUBLE_EQ(d("spawn_prior_yaw_sigma"), 0.3);
  EXPECT_DOUBLE_EQ(d("suspect_radius"), 5.0);
  EXPECT_DOUBLE_EQ(d("suspect_yaw_sigma"), 0.5);
  EXPECT_EQ(i("suspect_global_fallback_candidates"), 0);
  EXPECT_EQ(i("sweep_count"), 6);
  EXPECT_EQ(i("max_hypotheses"), 60);
  EXPECT_DOUBLE_EQ(d("max_time_s"), 3.0);
  EXPECT_DOUBLE_EQ(d("ambiguity_ratio"), 1.5);
  EXPECT_DOUBLE_EQ(d("lost_radius"), 8.0);
  EXPECT_DOUBLE_EQ(d("lost_unrestricted_after_s"), 5.0);
  // Stricter than the tracking gate (0.5 in the test setup).
  EXPECT_DOUBLE_EQ(d("max_accept_mean_error"), 0.35);
  EXPECT_LT(d("max_accept_mean_error"), node_->get_parameter("max_registration_mean_error").as_double());
  EXPECT_EQ(i("top_k"), 15);
  EXPECT_DOUBLE_EQ(d("distance_threshold"), 0.8);
  EXPECT_DOUBLE_EQ(d("yaw_gate_sigmas"), 3.0);
}

TEST_F(GlobalRelocalizationNodeTest, RejectsInvalidBundleAndGlobalParams)
{
  // Fail fast with a message that names the parameter and the problem.
  try {
    startNode({{"map_bundle", tmp_dir_ + "/does_not_exist"}});
    FAIL() << "a missing bundle must not start the node";
  } catch (const std::invalid_argument & ex) {
    EXPECT_NE(std::string(ex.what()).find("map_bundle"), std::string::npos) << ex.what();
    EXPECT_NE(std::string(ex.what()).find("invalid"), std::string::npos) << ex.what();
  }
  // The global search starts from odom->base_link.
  EXPECT_THROW(
    startNode({{"map_bundle", world_->bundle_dir}, {"robot_base_frame", ""}}),
    std::invalid_argument);
  EXPECT_THROW(startGlobalNode({{"global_reloc.retry_period_s", 0.0}}), std::invalid_argument);
  EXPECT_THROW(startGlobalNode({{"global_reloc.ambiguity_ratio", 0.9}}), std::invalid_argument);
  EXPECT_THROW(startGlobalNode({{"global_reloc.lost_radius", 0.0}}), std::invalid_argument);
  EXPECT_THROW(startGlobalNode({{"global_reloc.lost_radius", -1.0}}), std::invalid_argument);
  EXPECT_THROW(startGlobalNode({{"global_reloc.lost_radius", std::nan("")}}), std::invalid_argument);
  EXPECT_THROW(
    startGlobalNode({{"global_reloc.lost_unrestricted_after_s", -0.1}}), std::invalid_argument);
  EXPECT_THROW(
    startGlobalNode({{"global_reloc.lost_unrestricted_after_s", std::nan("")}}),
    std::invalid_argument);
  EXPECT_THROW(startGlobalNode({{"global_reloc.top_k", 0}}), std::invalid_argument);
  EXPECT_THROW(startGlobalNode({{"global_reloc.max_hypotheses", 0}}), std::invalid_argument);
  EXPECT_THROW(startGlobalNode({{"global_reloc.distance_threshold", -1.0}}), std::invalid_argument);
  EXPECT_THROW(startGlobalNode({{"global_reloc.spawn_prior_radius", 0.0}}), std::invalid_argument);
  EXPECT_THROW(startGlobalNode({{"global_reloc.num_threads", 0}}), std::invalid_argument);
  EXPECT_THROW(
    startGlobalNode({{"global_reloc.max_accept_mean_error", 0.0}}), std::invalid_argument);
  EXPECT_THROW(
    startGlobalNode({{"global_reloc.max_accept_mean_error", -0.1}}), std::invalid_argument);
  EXPECT_THROW(
    startGlobalNode({{"global_reloc.max_accept_mean_error", std::nan("")}}),
    std::invalid_argument);
  EXPECT_THROW(
    startGlobalNode({{"global_reloc.max_accept_mean_error",
      std::numeric_limits<double>::infinity()}}), std::invalid_argument);
}

// Without a bundle there is nothing to search: the service says so and the
// node behaves as before (the existing tests above cover that path).
TEST_F(GlobalRelocalizationNodeTest, WithoutBundleTheServiceRefuses)
{
  startNode();
  publishOdomToBase();
  const auto response = callRelocalize();
  ASSERT_NE(response, nullptr);
  EXPECT_FALSE(response->success);
  EXPECT_NE(response->message.find("map_bundle"), std::string::npos);
}

TEST_F(GlobalRelocalizationNodeTest, EmptyPriorPcdFallsBackToTheBundleMap)
{
  scan_source_ = nullptr;  // the whole map is seen from the start pose
  startGlobalNode({{"prior_pcd_file", ""}});
  publishOdomToBase();
  EXPECT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(planar(0, 0, 0));}, 15s));
}

// Kidnap: NORMAL, then the LIO restarts at a different place (odom->base
// resets to the origin, the robot is elsewhere). The restart seed is wrong and
// dropped, then the global search finds the true pose.
TEST_F(GlobalRelocalizationNodeTest, KidnapAfterLioRestartIsRelocalizedGlobally)
{
  const Eigen::Isometry3d map_to_odom = planar(1.0, 0.5, 0.1);
  const Eigen::Isometry3d odom_to_base = planar(1.0, 1.0, 0.3);
  const Eigen::Isometry3d map_to_base = map_to_odom * odom_to_base;
  startGlobalNode({
      {"spawn_prior.enabled", true},
      {"spawn_prior.red", std::vector<double>{
          map_to_base.translation().x(), map_to_base.translation().y(), yawOf(map_to_base)}},
      {"seed_max_attempts", 2},
    });
  startDynamicLio(odom_to_base);
  world_map_to_odom_ = map_to_odom;
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(map_to_odom);}, 20s));
  spinUntil([] {return false;}, 1000ms);

  // Picked up, carried to the other side of the partition and the LIO
  // restarted there: new odom origin == base.
  const Eigen::Isometry3d new_base = planar(8.5, 2.0, 2.0);
  odom_to_base_ = Eigen::Isometry3d::Identity();
  world_map_to_odom_ = new_base;
  ASSERT_TRUE(spinUntil([&] {return sawState("LOST");}, 5s));
  const auto lost_at = std::chrono::steady_clock::now();
  ASSERT_TRUE(spinUntil([&] {return sawState("LOST") && stateIs("NORMAL");}, 30s))
    << last_state_message_;
  const double recovery_s =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - lost_at).count();
  spinUntil([&] {return trusted_log_.size() >= 4;}, 3s);

  EXPECT_TRUE(settlesAt(new_base)) << mapToBaseError(new_base).first << " m, "
                                  << mapToBaseError(new_base).second << " rad";
  EXPECT_TRUE(sawStateMessage("global relocalization accepted: candidate kf="));
  EXPECT_EQ(trusted_log_, (std::vector<bool>{false, true, false, true}));
  EXPECT_EQ(
    statesWithoutDegraded(),
    (std::vector<std::string>{"INITIALIZING", "NORMAL", "LOST", "NORMAL"}));
  const auto search_s = acceptedSearchSeconds();
  ASSERT_TRUE(search_s.has_value());
  std::cout << "[ INFO ] kidnap: global search " << *search_s << " s, LOST to NORMAL "
            << recovery_s << " s" << std::endl;
  RecordProperty("global_search_seconds", std::to_string(*search_s));
}

// require_seed_for_initial_alignment with no seed: INITIALIZING never aligns
// from init_pose, the global search provides the first pose.
TEST_F(GlobalRelocalizationNodeTest, RequiredSeedMissingStartsGlobalSearch)
{
  startGlobalNode({{"require_seed_for_initial_alignment", true}});
  publishOdomToBase();
  const Eigen::Isometry3d truth = planar(8.0, 5.5, -1.2);
  world_map_to_odom_ = truth;  // odom->base is the identity

  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL");}, 30s)) << last_state_message_;
  EXPECT_TRUE(settlesAt(truth)) << mapToBaseError(truth).first << " m";
  EXPECT_TRUE(mapToOdomNear(truth));
  EXPECT_EQ(state_log_, (std::vector<std::string>{"INITIALIZING", "NORMAL"}));
  EXPECT_TRUE(sawStateMessage("global relocalization accepted"));
}

// Without a seed the init_pose alignment gets init_timeout_s; when the robot
// is not at init_pose the global search takes over after that.
TEST_F(GlobalRelocalizationNodeTest, InitPoseAlignmentFailingStartsGlobalSearchAfterTimeout)
{
  startGlobalNode({{"global_reloc.init_timeout_s", 2.0}});
  publishOdomToBase();
  const Eigen::Isometry3d truth = planar(2.5, 5.5, 0.4);
  world_map_to_odom_ = truth;

  const auto start = std::chrono::steady_clock::now();
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL");}, 30s)) << last_state_message_;
  const double seconds =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  EXPECT_GT(seconds, 2.0);  // not before the timeout
  EXPECT_TRUE(settlesAt(truth));
  EXPECT_TRUE(sawStateMessage("global relocalization accepted"));
}

// A spawn prior far from the truth: the seed fails and is dropped; the search
// is restricted to the prior's radius, so it must NOT jump to the (unrelated)
// true position. The operator can still force a whole-map search.
TEST_F(GlobalRelocalizationNodeTest, WrongSpawnPriorDoesNotJumpAndRelocalizeServiceFixesIt)
{
  const Eigen::Isometry3d truth = planar(9.0, 6.0, -2.0);
  startGlobalNode({
      {"spawn_prior.enabled", true},
      {"spawn_prior.red", std::vector<double>{2.0, 2.0, 0.0}},  // 8 m away
      {"seed_max_attempts", 2},
    });
  publishOdomToBase();
  world_map_to_odom_ = truth;

  // Long enough for the seed to be dropped and several prior-filtered searches.
  EXPECT_FALSE(spinUntil([&] {return stateIs("NORMAL") || stateIs("LOST");}, 10s));
  EXPECT_EQ(state_log_, (std::vector<std::string>{"INITIALIZING"}));
  EXPECT_FALSE(lookupMapToOdom().has_value()) << "nothing may be published without a pose";
  EXPECT_FALSE(sawStateMessage("global relocalization accepted"));
  EXPECT_NE(last_state_message_.find("[global: "), std::string::npos) << last_state_message_;

  // The documented way out: ~/relocalize searches the whole map.
  const auto response = callRelocalize();
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->success) << response->message;
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL");}, 30s)) << last_state_message_;
  EXPECT_TRUE(settlesAt(truth));
  EXPECT_TRUE(sawStateMessage("global relocalization accepted"));
}

// In a point symmetric arena the same scan matches two places. Without a
// prior the search must refuse to pick one; with a spawn prior near the truth
// only the right half is a candidate.
TEST_F(GlobalRelocalizationNodeTest, SymmetricArenaIsAmbiguousWithoutPriorAndResolvedWithPrior)
{
  useWorld(*symmetric_);
  const Eigen::Isometry3d truth = planar(2.5, 5.5, 0.4);  // twin: (9.5, 2.5, 0.4 + pi)
  {
    startGlobalNode({{"require_seed_for_initial_alignment", true}});
    publishOdomToBase();
    world_map_to_odom_ = truth;
    EXPECT_FALSE(spinUntil([&] {return stateIs("NORMAL");}, 9s));
    EXPECT_EQ(state_log_, (std::vector<std::string>{"INITIALIZING"}));
    EXPECT_TRUE(sawStateMessage("ambiguous")) << last_state_message_;
    EXPECT_FALSE(lookupMapToOdom().has_value());
    // The operator can resolve it by hand.
    const auto response = callRelocalize();
    ASSERT_NE(response, nullptr);
    EXPECT_TRUE(response->success);
    EXPECT_FALSE(spinUntil([&] {return stateIs("NORMAL");}, 4s));
  }
  // Fresh node with a spawn prior 2.6 m off (the seed alignment cannot bridge
  // that): the search around the prior picks the right half.
  executor_.remove_node(node_);
  node_.reset();
  state_log_.clear();
  state_messages_.clear();
  trusted_log_.clear();
  startGlobalNode({
      {"spawn_prior.enabled", true},
      {"spawn_prior.red", std::vector<double>{2.5 + 2.6, 5.5, 0.4}},
      {"seed_max_attempts", 2},
    });
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL");}, 30s)) << last_state_message_;
  EXPECT_TRUE(settlesAt(truth)) << mapToBaseError(truth).first << " m, "
                               << mapToBaseError(truth).second << " rad";
  EXPECT_TRUE(sawStateMessage("global relocalization accepted"));
}

// Tracking keeps going while a (slow) global search runs on the worker.
TEST_F(GlobalRelocalizationNodeTest, MapToOdomKeepsPublishingDuringGlobalSearch)
{
  // Every hypothesis runs (no early accept): a few hundred GICP runs.
  startGlobalNode({
      {"global_reloc.early_accept_mean_error", 1.0e-9},
      {"global_reloc.top_k", 40},
      {"global_reloc.candidate_nms_radius", 0.0},
      {"global_reloc.sweep_count", 24},
      {"global_reloc.max_hypotheses", 600},
      {"global_reloc.max_time_s", 2.5},
    });
  publishOdomToBase();
  const Eigen::Isometry3d truth = planar(2.5, 5.5, 0.4);
  world_map_to_odom_ = truth;
  // Seed so that the node is tracking (the search is requested from NORMAL).
  ASSERT_TRUE(spinUntil([&] {return seed_pub_->get_subscription_count() > 0;}, 5s));
  publishSeed(truth);
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL");}, 20s));
  // Let the scan buffer fill up.
  spinUntil([] {return false;}, 1500ms);

  sample_map_odom_ = true;
  map_odom_stamps_.clear();
  const auto response = callRelocalize();
  ASSERT_NE(response, nullptr);
  ASSERT_TRUE(response->success);
  const double requested_at = helper_->now().seconds();
  ASSERT_TRUE(spinUntil([&] {return sawStateMessage("global relocalization accepted");}, 30s))
    << last_state_message_;
  // Some slack after the end.
  spinUntil([] {return false;}, 300ms);
  sample_map_odom_ = false;

  const auto search_s = acceptedSearchSeconds();
  ASSERT_TRUE(search_s.has_value());
  double max_gap = 0.0;
  int count = 0;
  double previous = -1.0;
  for (const double stamp : map_odom_stamps_) {
    if (stamp < requested_at) {
      continue;
    }
    ++count;
    if (previous >= 0.0) {
      max_gap = std::max(max_gap, stamp - previous);
    }
    previous = stamp;
  }
  std::cout << "[ INFO ] slow search: " << *search_s << " s, " << count
            << " map->odom stamps, max gap " << max_gap << " s" << std::endl;
  EXPECT_GT(*search_s, 0.3) << "the search was too short to prove anything";
  EXPECT_LT(max_gap, 0.3);
  // About 20 per second.
  EXPECT_GT(count, static_cast<int>(10.0 * *search_s));
  EXPECT_TRUE(settlesAt(truth));
}

// SUSPECT: the cheap recovery from the last trusted map->odom fails (the odom
// frame jumped), then the search around the last trusted map->base finds the
// robot, which did not move.
TEST_F(GlobalRelocalizationNodeTest, SuspectFallsBackToLocalSearchAfterFailedRecovery)
{
  const Eigen::Isometry3d map_to_odom = planar(1.0, 0.5, 0.1);
  const Eigen::Isometry3d odom_to_base = planar(1.0, 1.0, 0.3);
  const Eigen::Isometry3d map_to_base = map_to_odom * odom_to_base;
  startGlobalNode({
      {"spawn_prior.enabled", true},
      {"spawn_prior.red", std::vector<double>{
          map_to_base.translation().x(), map_to_base.translation().y(), yawOf(map_to_base)}},
    });
  startDynamicLio(odom_to_base);
  world_map_to_odom_ = map_to_odom;
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(map_to_odom);}, 20s));
  spinUntil([] {return false;}, 1000ms);

  // The LIO jumps 3 m (velocity fault); its odom frame, and the cloud with it,
  // moved by that much, the robot did not.
  const Eigen::Isometry3d new_odom_to_base = odom_to_base * planar(3.0, 0.0, 0.0);
  world_map_to_odom_ = map_to_base * new_odom_to_base.inverse();
  odom_to_base_ = new_odom_to_base;
  ASSERT_TRUE(spinUntil([&] {return sawState("SUSPECT");}, 5s));
  ASSERT_TRUE(spinUntil([&] {return sawState("SUSPECT") && stateIs("NORMAL");}, 30s))
    << last_state_message_;
  EXPECT_TRUE(settlesAt(map_to_base));
  EXPECT_TRUE(sawStateMessage("global relocalization accepted"));
}

// The registration buffer holds up to one cycle (0.5 s) of scans. A LIO fault
// that strikes while it still contains scans taken BEFORE the jump must drop
// them: they agree with the last trusted map->odom, so a registration from that
// guess would "recover" onto stale data (small residual, full rank) and report a
// trusted pose although odom->base jumped and the cloud moved with it.
// Deterministic setup: align to a registration cycle that just finished, put two
// pre-fault scans in the buffer, trigger the fault, add one post-fault scan; the
// next cycle then sees both kinds.
TEST_F(GlobalRelocalizationNodeTest, LioFaultDropsPreFaultScansFromRegistrationBuffer)
{
  const Eigen::Isometry3d map_to_odom = planar(1.0, 0.5, 0.1);
  const Eigen::Isometry3d odom_to_base = planar(1.0, 1.0, 0.3);
  const Eigen::Isometry3d map_to_base = map_to_odom * odom_to_base;
  startGlobalNode({
      {"spawn_prior.enabled", true},
      {"spawn_prior.red", std::vector<double>{
          map_to_base.translation().x(), map_to_base.translation().y(), yawOf(map_to_base)}},
    });
  startDynamicLio(odom_to_base);
  world_map_to_odom_ = map_to_odom;
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(map_to_odom);}, 20s));
  spinUntil([] {return false;}, 1000ms);

  // Align to a registration cycle that has just finished (status is published
  // at its end), then take over the cloud stream.
  int cycles = status_true_ + status_false_;
  ASSERT_TRUE(spinUntil([&] {return status_true_ + status_false_ > cycles;}, 3s));
  cloud_enabled_ = false;
  cycles = status_true_ + status_false_;
  const int accepted_before = status_true_;

  // Two scans from before the fault (old odom frame) sit in the buffer ...
  publishCloud();
  publishCloud();
  spinUntil([] {return false;}, 30ms);

  // ... then the LIO jumps 3 m and its odom frame, and the cloud with it, moves
  // while the robot does not.
  const Eigen::Isometry3d new_odom_to_base = odom_to_base * planar(3.0, 0.0, 0.0);
  world_map_to_odom_ = map_to_base * new_odom_to_base.inverse();
  odom_to_base_ = new_odom_to_base;
  ASSERT_TRUE(spinUntil([&] {return sawState("SUSPECT");}, 2s));
  if (status_true_ + status_false_ != cycles) {
    GTEST_SKIP() << "a registration cycle ran before the fault was seen: the scenario "
                    "(pre-fault scans still buffered) was not established";
  }

  // One scan from after the fault (new odom frame).
  publishCloud();
  ASSERT_TRUE(spinUntil([&] {return status_true_ + status_false_ > cycles;}, 3s));

  // The cycle that follows the fault may only see the post-fault scan: the
  // recovery from the last trusted map->odom must fail, not be satisfied by
  // the stale scans.
  EXPECT_EQ(status_true_, accepted_before)
    << "the recovery was accepted although only stale pre-fault scans match it";
  EXPECT_FALSE(sawStateMessage("recovery accepted"));
  EXPECT_TRUE(stateIs("SUSPECT"));

  // With the scan stream back, the search around the last trusted map->base
  // finds the robot, which did not move.
  cloud_enabled_ = true;
  ASSERT_TRUE(spinUntil([&] {return sawState("SUSPECT") && stateIs("NORMAL");}, 30s))
    << last_state_message_;
  EXPECT_TRUE(settlesAt(map_to_base));
  EXPECT_TRUE(sawStateMessage("global relocalization accepted"));
}

// Kidnap: the robot is carried 2.5 m while the LIO odom stays put, so the scans
// no longer match the prior map. The registrations are well supported (many
// inliers) but grossly wrong (large mean error): they count as mismatches, the
// node escalates to SUSPECT (pose_trusted false) instead of sitting in
// OBS_DEGRADED, and the local search around the last trusted pose finds the
// robot. Returns the seconds from the kidnap to SUSPECT.
class KidnapScenario
{
public:
  const Eigen::Isometry3d odom_to_base = planar(1.0, 1.0, 0.3);
  Eigen::Isometry3d true_start{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d true_end{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d start_map_to_odom() const {return true_start * odom_to_base.inverse();}
  Eigen::Isometry3d end_map_to_odom() const {return true_end * odom_to_base.inverse();}
};

TEST_F(GlobalRelocalizationNodeTest, KidnapWithGrossMismatchGoesSuspectAndLocalSearchRecovers)
{
  KidnapScenario k;
  k.true_start = planar(1.5, 5.0, 0.4);
  k.true_end = planar(3.5, 6.5, 0.4);  // 2.5 m away
  startGlobalNode({
      {"spawn_prior.enabled", true},
      {"spawn_prior.red", std::vector<double>{1.5, 5.0, 0.4}},
      {"max_registration_mean_error", kMismatchTestMaxMeanError},
      {"global_reloc.max_accept_mean_error", kMismatchTestMaxAcceptMeanError},
    });
  startDynamicLio(k.odom_to_base);
  world_map_to_odom_ = k.start_map_to_odom();
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(k.start_map_to_odom());},
    20s)) << last_state_message_;
  spinUntil([] {return false;}, 1000ms);

  // The odom frame does not move: only the geometry the scan sees does.
  const auto kidnap_time = std::chrono::steady_clock::now();
  world_map_to_odom_ = k.end_map_to_odom();
  ASSERT_TRUE(spinUntil([&] {return sawState("OBS_DEGRADED");}, 5s));
  // Not updated by the bad registrations: the published pose is still the old one.
  EXPECT_TRUE(mapToOdomNear(k.start_map_to_odom()));
  ASSERT_TRUE(spinUntil([&] {return sawState("SUSPECT");}, 10s)) << last_state_message_;
  const double to_suspect_s =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - kidnap_time).count();
  std::cout << "[ INFO ] kidnap -> SUSPECT after " << to_suspect_s << " s" << std::endl;
  // conflicts_before_suspect (7) x 0.5 s plus the latency of the first scan.
  EXPECT_LT(to_suspect_s, 7 * 0.5 + 2.0);
  EXPECT_TRUE(sawStateMessage("persistent registration mismatch") ||
    sawStateMessage("innovation conflicts"));
  EXPECT_FALSE(trusted_log_.empty());
  EXPECT_FALSE(trusted_log_.back());

  ASSERT_TRUE(spinUntil([&] {return sawState("SUSPECT") && stateIs("NORMAL");}, 30s))
    << last_state_message_;
  EXPECT_TRUE(sawStateMessage("global relocalization accepted"));
  EXPECT_TRUE(settlesAt(k.true_end)) << mapToBaseError(k.true_end).first << " m, "
                                    << mapToBaseError(k.true_end).second << " rad";
  EXPECT_FALSE(sawState("LOST"));
  EXPECT_TRUE(spinUntil([&] {return trusted_log_.size() >= 4;}, 3s));
  EXPECT_EQ(trusted_log_, (std::vector<bool>{false, true, false, true}));
}

// The acceptance limit of a search is independent of the tracking gate: with a
// limit no registration of the synthetic room can meet, the local search finds
// the true place but refuses it, says why, and the node does not return to
// NORMAL (the retries fail the same way, the failures add up to LOST).
TEST_F(GlobalRelocalizationNodeTest, SearchAboveMaxAcceptMeanErrorFailsAndNamesTheLimit)
{
  KidnapScenario k;
  k.true_start = planar(1.5, 5.0, 0.4);
  k.true_end = planar(3.5, 6.5, 0.4);
  startGlobalNode({
      {"spawn_prior.enabled", true},
      {"spawn_prior.red", std::vector<double>{1.5, 5.0, 0.4}},
      {"max_registration_mean_error", kMismatchTestMaxMeanError},
      {"global_reloc.max_accept_mean_error", 1.0e-6},
    });
  startDynamicLio(k.odom_to_base);
  world_map_to_odom_ = k.start_map_to_odom();
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(k.start_map_to_odom());},
    20s)) << last_state_message_;
  spinUntil([] {return false;}, 1000ms);

  world_map_to_odom_ = k.end_map_to_odom();
  ASSERT_TRUE(spinUntil([&] {return sawState("SUSPECT");}, 10s)) << last_state_message_;
  ASSERT_TRUE(spinUntil([&] {return sawStateMessage("max_accept_mean_error");}, 15s))
    << last_state_message_;
  // Several retries (every 2 s) all fail: never accepted, never NORMAL again.
  spinUntil([] {return false;}, 5000ms);
  EXPECT_FALSE(sawStateMessage("global relocalization accepted"));
  EXPECT_FALSE(stateIs("NORMAL")) << last_state_message_;
  EXPECT_FALSE(trusted_log_.empty());
  EXPECT_FALSE(trusted_log_.back());
}

// Same kidnap in the point-symmetric arena: the scan fits the twin place just
// as well, a search without a prior would be ambiguous. The local search around
// the last trusted pose only sees the right half (the twin is > 5 m away).
TEST_F(GlobalRelocalizationNodeTest, KidnapInSymmetricArenaIsResolvedByLocalPrior)
{
  useWorld(*symmetric_);
  KidnapScenario k;
  k.true_start = planar(2.5, 5.5, 0.4);  // twin: (9.5, 2.5, 0.4 + pi)
  k.true_end = planar(4.9, 6.2, 0.4);    // 2.5 m away; twin (7.1, 1.8) is > 6 m from the start
  startGlobalNode({
      {"spawn_prior.enabled", true},
      {"spawn_prior.red", std::vector<double>{2.5, 5.5, 0.4}},
      {"max_registration_mean_error", kMismatchTestMaxMeanError},
      {"global_reloc.max_accept_mean_error", kMismatchTestMaxAcceptMeanError},
      // The unrestricted fallback candidates of the SUSPECT search would bring
      // the twin place into the verification and make it ambiguous.
      {"global_reloc.suspect_global_fallback_candidates", 0},
    });
  startDynamicLio(k.odom_to_base);
  world_map_to_odom_ = k.start_map_to_odom();
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(k.start_map_to_odom());},
    30s)) << last_state_message_;
  spinUntil([] {return false;}, 1000ms);

  world_map_to_odom_ = k.end_map_to_odom();
  ASSERT_TRUE(spinUntil([&] {return sawState("SUSPECT");}, 10s)) << last_state_message_;
  EXPECT_FALSE(trusted_log_.back());
  ASSERT_TRUE(spinUntil([&] {return sawState("SUSPECT") && stateIs("NORMAL");}, 40s))
    << last_state_message_;
  EXPECT_TRUE(sawStateMessage("global relocalization accepted"));
  EXPECT_TRUE(settlesAt(k.true_end)) << mapToBaseError(k.true_end).first << " m, "
                                    << mapToBaseError(k.true_end).second << " rad";
  const Eigen::Isometry3d twin = planar(12.0, 8.0, M_PI) * k.true_end;
  EXPECT_GT(mapToBaseError(twin).first, 3.0) << "settled on the twin place";
  EXPECT_FALSE(sawStateMessage("ambiguous"));
}

// ---------------------------------------------------------------------------
// LOST: the last trusted pose is the first prior (restricted search), the whole map only
// later, and never for an ambiguous restricted answer.
//
// The twin of a map->base pose p in the point symmetric arena is (12, 8) - p with yaw + pi.
// The LIO restarts with the robot moved by more than the 2 m correction limit, so the
// restart seed from the last trusted pose is rejected and the LOST search decides.
// ---------------------------------------------------------------------------

TEST_F(GlobalRelocalizationNodeTest, LostParamsAreOverridable)
{
  startGlobalNode({
      {"global_reloc.lost_radius", 3.5},
      {"global_reloc.lost_unrestricted_after_s", 0.0},
      {"global_reloc.ambiguity_ratio", 2.0},
      {"state_machine.suspect_failures_before_lost", 2},
    });
  EXPECT_DOUBLE_EQ(node_->get_parameter("global_reloc.lost_radius").as_double(), 3.5);
  EXPECT_DOUBLE_EQ(node_->get_parameter("global_reloc.lost_unrestricted_after_s").as_double(), 0.0);
  EXPECT_DOUBLE_EQ(node_->get_parameter("global_reloc.ambiguity_ratio").as_double(), 2.0);
  EXPECT_EQ(node_->get_parameter("state_machine.suspect_failures_before_lost").as_int(), 2);
}

// Displaced by 2.6 m (well under half of the 7.6 m twin distance of the last trusted pose):
// with a radius that excludes the twin of the true place the restricted search is not
// ambiguous and picks the near one.
TEST_F(GlobalRelocalizationNodeTest, LostRestrictedSearchPicksTheNearerTwinInASymmetricArena)
{
  useWorld(*symmetric_);
  const Eigen::Isometry3d last = planar(2.5, 5.5, 0.4);   // twin (9.5, 2.5)
  const Eigen::Isometry3d truth = planar(4.5, 7.2, 1.4);  // 2.6 m away, twin (7.5, 0.8)
  startNormalAt(last, planar(1.0, 1.0, 0.3), lostTestParams({{"global_reloc.lost_radius", 4.0}}));

  restartLioAt(truth);
  ASSERT_TRUE(spinUntil([&] {return sawState("LOST");}, 5s));
  ASSERT_TRUE(spinUntil([&] {return sawState("LOST") && stateIs("NORMAL");}, 30s))
    << last_state_message_;
  EXPECT_TRUE(settlesAt(truth)) << mapToBaseError(truth).first << " m, "
                               << mapToBaseError(truth).second << " rad";
  const Eigen::Isometry3d twin = planar(12.0, 8.0, M_PI) * truth;
  EXPECT_GT(mapToBaseError(twin).first, 3.0) << "settled on the twin place";
  EXPECT_TRUE(sawStateMessage("searching (lost restricted (r=4.0 m))")) << last_state_message_;
  EXPECT_TRUE(sawStateMessage("global relocalization accepted: candidate kf="));
  EXPECT_TRUE(sawStateMessage("mode=lost, restricted"));
  EXPECT_FALSE(sawStateMessage("lost unrestricted"));
  EXPECT_FALSE(sawStateMessage("ambiguous"));
  EXPECT_EQ(trusted_log_, (std::vector<bool>{false, true, false, true}));
  EXPECT_EQ(
    statesWithoutDegraded(),
    (std::vector<std::string>{"INITIALIZING", "NORMAL", "LOST", "NORMAL"}));
}

// The true place and its twin are equally far from the last trusted pose (4.3 m each, both
// inside the 8 m radius): the arena cannot tell them apart, so the node refuses and stays
// LOST and untrusted. The ambiguous restricted answer does not escalate to the unrestricted
// search, although lost_unrestricted_after_s is short here.
TEST_F(GlobalRelocalizationNodeTest, LostRestrictedSearchRefusesTwinsEquallyNearTheLastPose)
{
  useWorld(*symmetric_);
  const Eigen::Isometry3d last = planar(6.79, 5.84, 1.2);  // on the bisector of truth and twin
  const Eigen::Isometry3d truth = planar(2.5, 5.5, 0.4);   // twin (9.5, 2.5)
  startNormalAt(last, planar(1.0, 1.0, 0.3), lostTestParams({
      {"global_reloc.lost_radius", 8.0},
      {"global_reloc.lost_unrestricted_after_s", 2.0},
    }));

  restartLioAt(truth);
  ASSERT_TRUE(spinUntil([&] {return sawState("LOST");}, 5s));
  ASSERT_TRUE(spinUntil([&] {return sawStateMessage("lost restricted (r=8.0 m): ambiguous");},
    30s)) << last_state_message_;
  // Several more retries (every 2 s): still ambiguous, never escalated, never a pose.
  spinUntil([] {return false;}, 8000ms);
  EXPECT_TRUE(stateIs("LOST")) << last_state_message_;
  EXPECT_FALSE(sawStateMessage("lost unrestricted"));
  EXPECT_FALSE(sawStateMessage("global relocalization accepted"));
  EXPECT_NE(last_state_message_.find("[global: "), std::string::npos) << last_state_message_;
  EXPECT_FALSE(trusted_log_.empty());
  EXPECT_FALSE(trusted_log_.back());
  EXPECT_EQ(
    statesWithoutDegraded(), (std::vector<std::string>{"INITIALIZING", "NORMAL", "LOST"}));
}

// The truth is outside the restricted radius (4.1 m from the last trusted pose, radius 3 m):
// the restricted search ends without a pose; the unrestricted one waits for
// lost_unrestricted_after_s of LOST time, then runs and is ambiguous in the symmetric arena
// (no usable prior): the node still refuses.
TEST_F(GlobalRelocalizationNodeTest, LostUnrestrictedFallbackWaitsAndIsAmbiguousInASymmetricArena)
{
  useWorld(*symmetric_);
  const double after_s = 6.0;
  const Eigen::Isometry3d last = planar(2.5, 5.5, 0.4);
  const Eigen::Isometry3d truth = planar(6.5, 6.5, 1.4);  // 4.1 m away, twin (5.5, 1.5)
  startNormalAt(last, planar(1.0, 1.0, 0.3), lostTestParams({
      {"global_reloc.lost_radius", 3.0},
      {"global_reloc.lost_unrestricted_after_s", after_s},
    }));

  restartLioAt(truth);
  ASSERT_TRUE(spinUntil([&] {return sawState("LOST");}, 5s));
  const auto lost_at = std::chrono::steady_clock::now();
  ASSERT_TRUE(spinUntil([&] {return sawStateMessage("lost restricted (r=3.0 m): ");}, 20s))
    << last_state_message_;
  EXPECT_FALSE(sawStateMessage("lost restricted (r=3.0 m): ambiguous"));
  EXPECT_FALSE(sawStateMessage("lost unrestricted"));

  ASSERT_TRUE(spinUntil([&] {return sawStateMessage("lost unrestricted");}, 30s))
    << last_state_message_;
  const double waited_s =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - lost_at).count();
  std::cout << "[ INFO ] unrestricted LOST search started " << waited_s << " s into LOST"
            << std::endl;
  EXPECT_GT(waited_s, after_s - 0.3);

  ASSERT_TRUE(spinUntil([&] {return sawStateMessage("lost unrestricted: ambiguous");}, 30s))
    << last_state_message_;
  spinUntil([] {return false;}, 3000ms);
  EXPECT_TRUE(stateIs("LOST")) << last_state_message_;
  EXPECT_FALSE(sawStateMessage("global relocalization accepted"));
  EXPECT_FALSE(trusted_log_.back());
}

// ~/relocalize is an explicit unrestricted search: it finds a robot that is farther than the
// LOST radius at once, without waiting for lost_unrestricted_after_s (60 s here).
TEST_F(GlobalRelocalizationNodeTest, RelocalizeServiceStaysUnrestrictedInLost)
{
  const Eigen::Isometry3d odom_to_base = planar(1.0, 1.0, 0.3);
  const Eigen::Isometry3d last = planar(1.9, 1.6, 0.4);
  const Eigen::Isometry3d truth = planar(8.5, 2.0, 2.0);  // 6.6 m away
  startNormalAt(last, odom_to_base, lostTestParams({
      {"global_reloc.lost_radius", 3.0},
      {"global_reloc.lost_unrestricted_after_s", 60.0},
    }));

  restartLioAt(truth);
  ASSERT_TRUE(spinUntil([&] {return sawState("LOST");}, 5s));
  ASSERT_TRUE(spinUntil([&] {return sawStateMessage("lost restricted (r=3.0 m): ");}, 20s))
    << last_state_message_;
  EXPECT_TRUE(stateIs("LOST"));
  EXPECT_FALSE(sawStateMessage("lost unrestricted"));

  const auto response = callRelocalize();
  ASSERT_NE(response, nullptr);
  ASSERT_TRUE(response->success) << response->message;
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL");}, 30s)) << last_state_message_;
  EXPECT_TRUE(settlesAt(truth)) << mapToBaseError(truth).first << " m";
  EXPECT_TRUE(sawStateMessage("mode=global"));
  EXPECT_FALSE(sawStateMessage("mode=lost"));
}

// Default radius (8 m): a robot carried 6.6 m in an asymmetric room is found by the restricted
// search alone, and the status / log text says which mode ran.
TEST_F(GlobalRelocalizationNodeTest, LostRestrictedSearchRecoversAndNamesTheMode)
{
  const Eigen::Isometry3d last = planar(1.9, 1.6, 0.4);
  const Eigen::Isometry3d truth = planar(8.5, 2.0, 2.0);  // 6.6 m away, radius 8
  startNormalAt(last, planar(1.0, 1.0, 0.3), lostTestParams());

  restartLioAt(truth);
  ASSERT_TRUE(spinUntil([&] {return sawState("LOST");}, 5s));
  ASSERT_TRUE(spinUntil([&] {return sawState("LOST") && stateIs("NORMAL");}, 30s))
    << last_state_message_;
  EXPECT_TRUE(settlesAt(truth));
  EXPECT_TRUE(sawStateMessage("searching (lost restricted (r=8.0 m))"));
  EXPECT_TRUE(sawStateMessage("mode=lost, restricted"));
  EXPECT_FALSE(sawStateMessage("lost unrestricted"));
}

// SUSPECT first: a kidnap beyond suspect_radius (6.1 m against 5.0 m) is not found by the
// local search, which says so with the radius; after the failures the node is LOST and the
// restricted LOST search (radius 8 m around the last trusted pose) finds the robot. The
// SUSPECT -> LOST step takes the configured 6 failures.
TEST_F(GlobalRelocalizationNodeTest, KidnapBeyondSuspectRadiusEndsInLostAndRestrictedSearchRecovers)
{
  LogCapture log;
  KidnapScenario k;
  k.true_start = planar(1.5, 5.0, 0.4);
  k.true_end = planar(7.5, 6.0, 0.4);  // 6.1 m away
  startGlobalNode(lostTestParams({
      {"spawn_prior.enabled", true},
      {"spawn_prior.red", std::vector<double>{1.5, 5.0, 0.4}},
    }));
  startDynamicLio(k.odom_to_base);
  world_map_to_odom_ = k.start_map_to_odom();
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(k.start_map_to_odom());},
    20s)) << last_state_message_;
  spinUntil([] {return false;}, 1000ms);

  world_map_to_odom_ = k.end_map_to_odom();  // the odom frame stays, the scan changes
  ASSERT_TRUE(spinUntil([&] {return sawState("SUSPECT");}, 10s)) << last_state_message_;
  ASSERT_TRUE(spinUntil([&] {return sawState("LOST");}, 30s)) << last_state_message_;
  EXPECT_TRUE(sawStateMessage("6 consecutive recovery failures")) << last_state_message_;
  EXPECT_TRUE(log.contains("SUSPECT local search: no candidate verified within 5.0 m"));
  ASSERT_TRUE(spinUntil([&] {return sawState("LOST") && stateIs("NORMAL");}, 40s))
    << last_state_message_;
  EXPECT_TRUE(settlesAt(k.true_end)) << mapToBaseError(k.true_end).first << " m, "
                                    << mapToBaseError(k.true_end).second << " rad";
  EXPECT_TRUE(sawStateMessage("mode=lost, restricted"));
  EXPECT_FALSE(sawStateMessage("lost unrestricted"));
  EXPECT_EQ(
    statesWithoutDegraded(),
    (std::vector<std::string>{"INITIALIZING", "NORMAL", "SUSPECT", "LOST", "NORMAL"}));
}

// The failure count of SUSPECT is configurable and named in the reason.
TEST_F(GlobalRelocalizationNodeTest, SuspectFailureCountIsConfigurable)
{
  KidnapScenario k;
  k.true_start = planar(1.5, 5.0, 0.4);
  k.true_end = planar(7.5, 6.0, 0.4);
  startGlobalNode(lostTestParams({
      {"spawn_prior.enabled", true},
      {"spawn_prior.red", std::vector<double>{1.5, 5.0, 0.4}},
      {"state_machine.suspect_failures_before_lost", 2},
    }));
  startDynamicLio(k.odom_to_base);
  world_map_to_odom_ = k.start_map_to_odom();
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(k.start_map_to_odom());},
    20s)) << last_state_message_;
  spinUntil([] {return false;}, 1000ms);

  world_map_to_odom_ = k.end_map_to_odom();
  ASSERT_TRUE(spinUntil([&] {return sawState("LOST");}, 30s)) << last_state_message_;
  EXPECT_TRUE(sawStateMessage("2 consecutive recovery failures")) << last_state_message_;
  EXPECT_FALSE(sawStateMessage("6 consecutive recovery failures"));
}

// ---------------------------------------------------------------------------
// Self map mode (self_map.enabled): no prior map at all. The map frame is the LIO
// odom frame at the start (map->odom = init_pose or the spawn prior pose), tracking
// is off, the node builds a map from its own scans while it is NORMAL and uses it
// to find its place again after a LIO restart.
// ---------------------------------------------------------------------------

struct SelfMapStatus
{
  int keyframes{-1};
  int points{-1};
};

// "[self map: kf=N pts=M]" of a state message.
SelfMapStatus parseSelfMapStatus(const std::string & message)
{
  static const std::regex pattern("\\[self map: kf=([0-9]+) pts=([0-9]+)\\]");
  std::smatch match;
  SelfMapStatus status;
  if (std::regex_search(message, match, pattern)) {
    status.keyframes = std::stoi(match[1].str());
    status.points = std::stoi(match[2].str());
  }
  return status;
}

// The true pose fits the self map at 0.001 - 0.004 in the synthetic room, a wrong
// pose at 0.011 and more (a restart seed from the old pose, 5.5 m off, was accepted
// at 0.011 with the limits of the kidnap tests above), so the limits are tighter.
constexpr double kSelfMapTestMaxMeanError = 0.01;
constexpr double kSelfMapTestMaxAcceptMeanError = 0.006;

class SelfMapNodeTest : public RelocalizationNodeTest
{
protected:
  void SetUp() override
  {
    RelocalizationNodeTest::SetUp();
    walls_ = asymmetricWalls();
    relocalize_client_ = helper_->create_client<std_srvs::srv::Trigger>(
      "/small_gicp_relocalization/relocalize");
    // The robot only sees what the walls do not hide from its true position.
    scan_source_ = [this] {
        return visibleFrom(map_, walls_, trueBase().translation().head<2>());
      };
  }

  void TearDown() override
  {
    relocalize_client_.reset();
    RelocalizationNodeTest::TearDown();
  }

  // True pose of base_link in the room (= in the map frame of the node, which
  // starts at the first pose).
  Eigen::Isometry3d trueBase() const
  {
    return world_map_to_odom_ * (dynamic_lio_ ? odom_to_base_ : Eigen::Isometry3d::Identity());
  }

  // The synthetic room fits a wall almost perfectly even from a wrong pose, so the
  // limits are scaled down (kSelfMapTest*): a wrong seed or hypothesis is on the
  // wrong side of them.
  void startSelfMapNode(
    const Eigen::Isometry3d & first_pose, std::vector<rclcpp::Parameter> extra = {})
  {
    std::vector<rclcpp::Parameter> params{
      {"prior_pcd_file", std::string()},
      {"self_map.enabled", true},
      {"init_pose", std::vector<double>{
          first_pose.translation().x(), first_pose.translation().y(), 0.0, 0.0, 0.0,
          yawOf(first_pose)}},
      {"max_registration_mean_error", kSelfMapTestMaxMeanError},
      {"global_reloc.max_accept_mean_error", kSelfMapTestMaxAcceptMeanError},
    };
    params.insert(params.end(), extra.begin(), extra.end());
    startNode(params);
  }

  // Starts the node and the fake LIO at `first_pose` (odom->base = identity) and
  // waits for NORMAL.
  void startMapping(
    const Eigen::Isometry3d & first_pose, std::vector<rclcpp::Parameter> extra = {})
  {
    startSelfMapNode(first_pose, std::move(extra));
    startDynamicLio(Eigen::Isometry3d::Identity());
    world_map_to_odom_ = first_pose;
    ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(first_pose);}, 15s))
      << last_state_message_;
  }

  // Drives the fake robot (holonomic; the yaw follows the heading at <= 1.5 rad/s)
  // through the room-frame waypoints.
  void driveRoom(const std::vector<Eigen::Vector2d> & waypoints, double speed = 2.0)
  {
    const double dt = 0.05;
    for (const Eigen::Vector2d & waypoint : waypoints) {
      for (int guard = 0; guard < 4000; ++guard) {
        const Eigen::Isometry3d room = trueBase();
        Eigen::Vector2d position = room.translation().head<2>();
        const Eigen::Vector2d delta = waypoint - position;
        const double distance = delta.norm();
        if (distance < 0.05) {
          break;
        }
        const double desired = std::atan2(delta.y(), delta.x());
        const double yaw =
          yawOf(room) + std::clamp(wrapAngle(desired - yawOf(room)), -1.5 * dt, 1.5 * dt);
        position += delta / distance * std::min(distance, speed * dt);
        odom_to_base_ = world_map_to_odom_.inverse() * planar(position.x(), position.y(), yaw);
        spinUntil([] {return false;}, 50ms);
      }
    }
  }

  // The loop through the room used to build the map (15.7 m from (2, 2)).
  static std::vector<Eigen::Vector2d> mappingLoop()
  {
    return {{2.0, 6.5}, {6.5, 6.5}, {9.5, 5.5}, {9.5, 2.0}};
  }

  // The LIO restarts: odom->base resets to the origin and the robot stands at
  // `room_pose` (the old pose when it was not moved).
  void restartLioAt(const Eigen::Isometry3d & room_pose)
  {
    odom_to_base_ = Eigen::Isometry3d::Identity();
    world_map_to_odom_ = room_pose;
  }

  std::pair<double, double> mapToBaseError(const Eigen::Isometry3d & expected)
  {
    try {
      const auto tf = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
      const Eigen::Isometry3d actual = tf2::transformToEigen(tf.transform);
      const Eigen::Isometry3d error = expected.inverse() * actual;
      return {error.translation().head<2>().norm(), std::abs(yawOf(error))};
    } catch (const tf2::TransformException &) {
      return {std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()};
    }
  }

  // Within 0.2 m and 4 degrees of `expected` once the TF has settled.
  bool settlesAt(const Eigen::Isometry3d & expected)
  {
    return spinUntil(
      [&] {
        const auto error = mapToBaseError(expected);
        return error.first < 0.2 && error.second < 4.0 * M_PI / 180.0;
      }, 3s);
  }

  SelfMapStatus selfMapStatus() const {return parseSelfMapStatus(last_state_message_);}

  // "time=0.12s" of the accepted message.
  std::optional<double> acceptedSearchSeconds() const
  {
    static const std::regex pattern("global relocalization accepted.*time=([0-9.]+)s");
    for (const auto & message : state_messages_) {
      std::smatch match;
      if (std::regex_search(message, match, pattern)) {
        return std::stod(match[1].str());
      }
    }
    return std::nullopt;
  }

  std::shared_ptr<std_srvs::srv::Trigger::Response> callRelocalize()
  {
    if (!relocalize_client_->wait_for_service(5s)) {
      return nullptr;
    }
    auto result = relocalize_client_->async_send_request(
      std::make_shared<std_srvs::srv::Trigger::Request>());
    if (!spinUntil([&] {return result.future.wait_for(0s) == std::future_status::ready;}, 5s)) {
      return nullptr;
    }
    return result.future.get();
  }

  std::vector<Wall> walls_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr relocalize_client_;
};

TEST_F(SelfMapNodeTest, DeclaresSelfMapParamsWithDocumentedDefaults)
{
  startNode();
  EXPECT_FALSE(node_->get_parameter("self_map.enabled").as_bool());
  EXPECT_DOUBLE_EQ(node_->get_parameter("self_map.refresh_period_s").as_double(), 3.0);
  EXPECT_EQ(node_->get_parameter("self_map.min_keyframes_for_search").as_int(), 3);
  EXPECT_DOUBLE_EQ(node_->get_parameter("self_map.keyframe_distance_m").as_double(), 1.0);
  EXPECT_DOUBLE_EQ(node_->get_parameter("self_map.keyframe_yaw_rad").as_double(), 0.52);
  EXPECT_EQ(node_->get_parameter("self_map.min_keyframe_points").as_int(), 300);
  EXPECT_EQ(node_->get_parameter("self_map.max_keyframes").as_int(), 600);
  EXPECT_DOUBLE_EQ(node_->get_parameter("self_map.map_voxel_m").as_double(), 0.15);
  EXPECT_EQ(node_->get_parameter("self_map.max_map_points").as_int(), 200000);
  EXPECT_DOUBLE_EQ(node_->get_parameter("self_map.query_voxel_m").as_double(), 0.2);
  // The descriptor of the self map = the defaults of the bundle tool.
  EXPECT_EQ(node_->get_parameter("self_map.scan_context.num_rings").as_int(), 30);
  EXPECT_EQ(node_->get_parameter("self_map.scan_context.num_sectors").as_int(), 90);
  EXPECT_DOUBLE_EQ(node_->get_parameter("self_map.scan_context.max_radius").as_double(), 15.0);
}

TEST_F(SelfMapNodeTest, SelfMapExcludesAPriorMapAndNeedsABaseFrame)
{
  // A prior map and a self map are two definitions of the map frame.
  try {
    startNode({{"self_map.enabled", true}});  // startNode passes prior_pcd_file
    FAIL() << "self_map.enabled with prior_pcd_file must not start";
  } catch (const std::invalid_argument & ex) {
    EXPECT_NE(std::string(ex.what()).find("self_map.enabled"), std::string::npos) << ex.what();
    EXPECT_NE(std::string(ex.what()).find("prior_pcd_file"), std::string::npos) << ex.what();
  }
  try {
    startNode({
        {"prior_pcd_file", std::string()}, {"self_map.enabled", true},
        {"map_bundle", tmp_dir_ + "/some_bundle"}});
    FAIL() << "self_map.enabled with map_bundle must not start";
  } catch (const std::invalid_argument & ex) {
    EXPECT_NE(std::string(ex.what()).find("self_map.enabled"), std::string::npos) << ex.what();
    EXPECT_NE(std::string(ex.what()).find("map_bundle"), std::string::npos) << ex.what();
  }
  EXPECT_THROW(
    startNode({
        {"prior_pcd_file", std::string()}, {"self_map.enabled", true},
        {"robot_base_frame", std::string()}}),
    std::invalid_argument);
  // Without a self map an empty prior is still refused.
  EXPECT_THROW(startNode({{"prior_pcd_file", std::string()}}), std::invalid_argument);
}

TEST_F(SelfMapNodeTest, RejectsInvalidSelfMapParams)
{
  const auto start = [this](rclcpp::Parameter parameter) {
      startNode({{"prior_pcd_file", std::string()}, {"self_map.enabled", true}, parameter});
    };
  EXPECT_THROW(start({"self_map.refresh_period_s", 0.0}), std::invalid_argument);
  EXPECT_THROW(start({"self_map.refresh_period_s", std::nan("")}), std::invalid_argument);
  EXPECT_THROW(start({"self_map.min_keyframes_for_search", 0}), std::invalid_argument);
  EXPECT_THROW(start({"self_map.keyframe_distance_m", -1.0}), std::invalid_argument);
  EXPECT_THROW(start({"self_map.keyframe_yaw_rad", 0.0}), std::invalid_argument);
  EXPECT_THROW(start({"self_map.min_keyframe_points", 0}), std::invalid_argument);
  EXPECT_THROW(start({"self_map.max_keyframes", 0}), std::invalid_argument);
  EXPECT_THROW(start({"self_map.map_voxel_m", 0.0}), std::invalid_argument);
  EXPECT_THROW(start({"self_map.max_map_points", 0}), std::invalid_argument);
  EXPECT_THROW(start({"self_map.query_voxel_m", -0.2}), std::invalid_argument);
  EXPECT_THROW(start({"self_map.scan_context.num_rings", 0}), std::invalid_argument);
  EXPECT_THROW(start({"self_map.scan_context.num_sectors", 1}), std::invalid_argument);
  EXPECT_THROW(start({"self_map.scan_context.max_radius", 0.0}), std::invalid_argument);
  // The search cannot need more keyframes than the map may ever have.
  EXPECT_THROW(
    startNode({
        {"prior_pcd_file", std::string()}, {"self_map.enabled", true},
        {"self_map.max_keyframes", 2}, {"self_map.min_keyframes_for_search", 3}}),
    std::invalid_argument);
  // Validated even while the mode is off.
  EXPECT_THROW(startNode({{"self_map.refresh_period_s", -1.0}}), std::invalid_argument);
}

// No map of any kind: the node still reaches NORMAL with map->odom = init_pose and
// a trusted pose, without a single GICP run (no accepted / rejected status).
TEST_F(SelfMapNodeTest, StartupReachesNormalWithoutAnyMapAtInitPose)
{
  const Eigen::Isometry3d first_pose = planar(2.0, 2.0, 0.3);
  startSelfMapNode(first_pose);
  publishOdomToBase();
  world_map_to_odom_ = first_pose;

  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL");}, 15s)) << last_state_message_;
  EXPECT_TRUE(spinUntil([&] {return mapToOdomNear(first_pose);}, 2s));
  // Several registration cycles later: still NORMAL, nothing was registered.
  spinUntil([] {return false;}, 4000ms);
  EXPECT_EQ(status_true_, 0);
  EXPECT_EQ(status_false_, 0) << "a GICP result was rejected";
  EXPECT_EQ(state_log_, (std::vector<std::string>{"INITIALIZING", "NORMAL"}));
  EXPECT_EQ(trusted_log_, (std::vector<bool>{false, true}));
  EXPECT_TRUE(mapToOdomNear(first_pose));
  EXPECT_NE(last_state_message_.find("NORMAL: "), std::string::npos);
  EXPECT_NE(last_state_message_.find("[self map: kf="), std::string::npos) << last_state_message_;
  EXPECT_EQ(last_state_message_.find("rejected"), std::string::npos);
  // A robot that does not move collects its first keyframe only.
  EXPECT_EQ(selfMapStatus().keyframes, 1) << last_state_message_;
}

TEST_F(SelfMapNodeTest, StartupWithoutInitPoseUsesIdentity)
{
  startNode({{"prior_pcd_file", std::string()}, {"self_map.enabled", true}});
  publishOdomToBase();
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(planar(0, 0, 0));}, 15s))
    << last_state_message_;
  EXPECT_EQ(trusted_log_, (std::vector<bool>{false, true}));
}

// The spawn prior pose defines the start of the map frame: map->odom = spawn *
// odom->base^-1 (the existing mapPoseToMapToOdom path), and it is no seed: no GICP.
TEST_F(SelfMapNodeTest, StartupWithSpawnPriorTakesMapToOdomFromTheSpawnPose)
{
  const Eigen::Isometry3d spawn = planar(3.0, 1.5, 0.7);
  const Eigen::Isometry3d odom_to_base = planar(1.0, 0.5, 0.2);
  startSelfMapNode(
    planar(9.0, 9.0, 0.0),  // init_pose is overruled by the spawn prior
    {{"spawn_prior.enabled", true},
      {"spawn_prior.red", std::vector<double>{3.0, 1.5, 0.7}}});
  startDynamicLio(odom_to_base);
  world_map_to_odom_ = spawn * odom_to_base.inverse();

  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL");}, 15s)) << last_state_message_;
  const Eigen::Isometry3d expected_map_to_odom = spawn * odom_to_base.inverse();
  EXPECT_TRUE(spinUntil([&] {return mapToOdomNear(expected_map_to_odom);}, 2s));
  EXPECT_LT(mapToBaseDistance(spawn), 0.05);
  spinUntil([] {return false;}, 3000ms);
  EXPECT_EQ(status_true_ + status_false_, 0);
  EXPECT_EQ(state_log_, (std::vector<std::string>{"INITIALIZING", "NORMAL"}));
  EXPECT_EQ(trusted_log_, (std::vector<bool>{false, true}));
}

// Driving through the room builds keyframes; the state never leaves NORMAL (no
// flapping, no OBS_DEGRADED: tracking is off) and map->odom stays the start pose.
TEST_F(SelfMapNodeTest, DrivingAccumulatesKeyframesAndStaysNormal)
{
  const Eigen::Isometry3d first_pose = planar(2.0, 2.0, 0.3);
  startMapping(first_pose);
  ASSERT_TRUE(spinUntil([&] {return selfMapStatus().keyframes == 1;}, 5s)) << last_state_message_;

  driveRoom(mappingLoop());
  spinUntil([&] {return selfMapStatus().keyframes >= 8;}, 3s);
  const SelfMapStatus after = selfMapStatus();
  std::cout << "[ INFO ] self map after the loop: kf=" << after.keyframes << " pts="
            << after.points << std::endl;
  EXPECT_GE(after.keyframes, 8);
  EXPECT_GT(after.points, 1000);
  EXPECT_EQ(state_log_, (std::vector<std::string>{"INITIALIZING", "NORMAL"}));
  EXPECT_EQ(trusted_log_, (std::vector<bool>{false, true}));
  EXPECT_EQ(status_true_ + status_false_, 0) << "tracking registration ran";
  EXPECT_TRUE(mapToOdomNear(first_pose)) << "map->odom moved without any correction";
  // The keyframe counter only grows.
  int previous = 0;
  for (const auto & message : state_messages_) {
    const int keyframes = parseSelfMapStatus(message).keyframes;
    if (keyframes >= 0) {
      EXPECT_GE(keyframes, previous);
      previous = keyframes;
    }
  }
  EXPECT_FALSE(sawStateMessage("too small"));
}

// Tracking is off: a sparse scan that would put the prior-map node into
// OBS_DEGRADED changes nothing here.
TEST_F(SelfMapNodeTest, WeakScansNeverDegradeTheState)
{
  startMapping(planar(2.0, 2.0, 0.3));
  scan_source_ = nullptr;
  cloud_filter_ = [](const pcl::PointXYZ & p) {
      return p.y < 0.01f && p.x > 8.0f && p.x < 8.6f;
    };
  spinUntil([] {return false;}, 5000ms);
  EXPECT_FALSE(sawState("OBS_DEGRADED"));
  EXPECT_FALSE(sawState("SUSPECT"));
  EXPECT_TRUE(stateIs("NORMAL"));
  EXPECT_EQ(status_true_ + status_false_, 0);
}

// A background rebuild of the registration target must not stall the 20 Hz TF.
TEST_F(SelfMapNodeTest, MapToOdomKeepsPublishingWhileTheSelfMapIsRebuilt)
{
  const Eigen::Isometry3d first_pose = planar(2.0, 2.0, 0.3);
  // Rebuild as often as possible while the map keeps changing.
  startMapping(first_pose, {{"self_map.refresh_period_s", 0.1}});
  sample_map_odom_ = true;
  map_odom_stamps_.clear();
  const double start_s = helper_->now().seconds();
  driveRoom(mappingLoop());
  spinUntil([] {return false;}, 500ms);
  sample_map_odom_ = false;
  const double duration_s = helper_->now().seconds() - start_s;

  double max_gap = 0.0;
  for (std::size_t i = 1; i < map_odom_stamps_.size(); ++i) {
    max_gap = std::max(max_gap, map_odom_stamps_[i] - map_odom_stamps_[i - 1]);
  }
  std::cout << "[ INFO ] rebuild: " << map_odom_stamps_.size() << " map->odom stamps in "
            << duration_s << " s, max gap " << max_gap << " s, kf="
            << selfMapStatus().keyframes << std::endl;
  EXPECT_LT(max_gap, 0.3);
  EXPECT_GT(static_cast<double>(map_odom_stamps_.size()), 12.0 * duration_s);
  EXPECT_TRUE(mapToOdomNear(first_pose));
}

// LIO restart with the robot where it was: LOST, then the internal restart seed
// (last trusted map->base, GICP against the self map) recovers; the global search
// is not needed. Mapping goes on in the one map frame afterwards.
TEST_F(SelfMapNodeTest, LioRestartWithoutMovingRecoversViaTheInternalSeed)
{
  startMapping(planar(2.0, 2.0, 0.3));
  driveRoom(mappingLoop());
  spinUntil([&] {return selfMapStatus().keyframes >= 8;}, 3s);
  // Let the rebuild install the map that includes the end of the loop.
  spinUntil([] {return false;}, 3500ms);
  const Eigen::Isometry3d here = trueBase();
  const int keyframes_before = selfMapStatus().keyframes;
  ASSERT_GE(keyframes_before, 8);

  restartLioAt(here);
  ASSERT_TRUE(spinUntil([&] {return sawState("LOST");}, 5s));
  const auto lost_at = std::chrono::steady_clock::now();
  ASSERT_TRUE(spinUntil([&] {return sawState("LOST") && stateIs("NORMAL");}, 20s))
    << last_state_message_;
  const double recovery_s =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - lost_at).count();
  std::cout << "[ INFO ] self map restart, robot not moved: LOST to NORMAL " << recovery_s
            << " s" << std::endl;
  EXPECT_TRUE(settlesAt(here)) << mapToBaseError(here).first << " m, "
                              << mapToBaseError(here).second << " rad";
  EXPECT_FALSE(sawStateMessage("global relocalization accepted")) << "the seed should do it";
  EXPECT_EQ(
    statesWithoutDegraded(),
    (std::vector<std::string>{"INITIALIZING", "NORMAL", "LOST", "NORMAL"}));
  EXPECT_EQ(trusted_log_, (std::vector<bool>{false, true, false, true}));

  // New scans go into the same map frame: drive on, stay NORMAL on the true pose,
  // and the map keeps growing around the old part.
  driveRoom({{6.0, 2.0}, {6.0, 1.0}, {9.5, 1.0}});
  spinUntil([&] {return selfMapStatus().keyframes > keyframes_before;}, 3s);
  EXPECT_GT(selfMapStatus().keyframes, keyframes_before);
  EXPECT_TRUE(stateIs("NORMAL")) << last_state_message_;
  EXPECT_TRUE(settlesAt(trueBase()));
}

// LIO restart where the robot was carried away: the restart seed (GICP from the
// old pose) is rejected, so the whole self map is searched and the true pose is
// found. Reports the recovery time.
TEST_F(SelfMapNodeTest, LioRestartAfterMovingTheRobotIsRelocalizedInTheSelfMap)
{
  startMapping(planar(2.0, 2.0, 0.3));
  driveRoom(mappingLoop());
  spinUntil([&] {return selfMapStatus().keyframes >= 8;}, 3s);
  spinUntil([] {return false;}, 3500ms);
  const Eigen::Isometry3d before = trueBase();

  // Carried 7 m to a part of the room the loop has seen, the LIO restarted there.
  const Eigen::Isometry3d moved = planar(3.5, 5.2, 2.0);
  ASSERT_GT((moved.translation() - before.translation()).norm(), 1.5);
  restartLioAt(moved);
  ASSERT_TRUE(spinUntil([&] {return sawState("LOST");}, 5s));
  const auto lost_at = std::chrono::steady_clock::now();
  ASSERT_TRUE(spinUntil([&] {return sawState("LOST") && stateIs("NORMAL");}, 40s))
    << last_state_message_;
  const double recovery_s =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - lost_at).count();
  const auto search_s = acceptedSearchSeconds();
  std::cout << "[ INFO ] self map restart, robot moved: LOST to NORMAL " << recovery_s
            << " s, search " << (search_s ? *search_s : -1.0) << " s" << std::endl;
  RecordProperty("self_map_moved_recovery_seconds", std::to_string(recovery_s));

  EXPECT_TRUE(sawStateMessage("global relocalization accepted: candidate kf="));
  // The restricted LOST search (around the last trusted pose, 6.8 m < 8 m) found it.
  EXPECT_TRUE(sawStateMessage("mode=lost, restricted"));
  EXPECT_TRUE(settlesAt(moved)) << mapToBaseError(moved).first << " m, "
                               << mapToBaseError(moved).second << " rad";
  EXPECT_EQ(
    statesWithoutDegraded(),
    (std::vector<std::string>{"INITIALIZING", "NORMAL", "LOST", "NORMAL"}));
  EXPECT_EQ(trusted_log_, (std::vector<bool>{false, true, false, true}));
  // The new map->odom is used for the scans that follow: still one frame.
  spinUntil([] {return false;}, 3000ms);
  EXPECT_TRUE(stateIs("NORMAL"));
  EXPECT_TRUE(settlesAt(moved));
}

// Restart before the map has min_keyframes_for_search keyframes: nothing to search,
// the node stays LOST (no crash), says why, and ~/relocalize answers instead of
// searching. An operator pose still gets it out.
TEST_F(SelfMapNodeTest, RestartBeforeTheMapIsBigEnoughStaysLostAndSaysSo)
{
  startMapping(planar(2.0, 2.0, 0.3), {{"seed_max_attempts", 2}});
  driveRoom({{2.0, 3.3}});  // 1.3 m: the first keyframe and one more
  spinUntil([] {return false;}, 1500ms);
  ASSERT_LT(selfMapStatus().keyframes, 3) << last_state_message_;
  ASSERT_GE(selfMapStatus().keyframes, 1);

  const Eigen::Isometry3d moved = planar(8.0, 5.0, 1.0);
  restartLioAt(moved);
  ASSERT_TRUE(spinUntil([&] {return sawState("LOST");}, 5s));
  EXPECT_TRUE(spinUntil([&] {return sawStateMessage("self map too small");}, 15s))
    << last_state_message_;
  spinUntil([] {return false;}, 3000ms);
  EXPECT_TRUE(stateIs("LOST")) << last_state_message_;
  EXPECT_FALSE(trusted_log_.back());
  EXPECT_NE(last_state_message_.find("self map too small"), std::string::npos)
    << last_state_message_;
  EXPECT_TRUE(lookupMapToOdom().has_value()) << "map->odom must keep publishing in LOST";

  const auto response = callRelocalize();
  ASSERT_NE(response, nullptr);
  EXPECT_FALSE(response->success);
  EXPECT_NE(response->message.find("too small"), std::string::npos) << response->message;
  EXPECT_TRUE(stateIs("LOST")) << last_state_message_;

  // The map covers the start only: carried back there, an operator pose is verified
  // against it (at `moved` the one keyframe sees nothing of the scan: no pose).
  const Eigen::Isometry3d first_pose = planar(2.0, 2.0, 0.3);
  world_map_to_odom_ = first_pose;
  publishInitialPose(first_pose);
  EXPECT_TRUE(spinUntil([&] {return stateIs("NORMAL");}, 15s)) << last_state_message_;
  EXPECT_TRUE(settlesAt(first_pose));
}

// Once the map is big enough ~/relocalize searches it, from NORMAL as well.
TEST_F(SelfMapNodeTest, RelocalizeServiceSearchesTheSelfMap)
{
  startMapping(planar(2.0, 2.0, 0.3));
  // Too small at first.
  {
    const auto response = callRelocalize();
    ASSERT_NE(response, nullptr);
    EXPECT_FALSE(response->success);
    EXPECT_NE(response->message.find("too small"), std::string::npos) << response->message;
  }
  driveRoom(mappingLoop());
  spinUntil([&] {return selfMapStatus().keyframes >= 8;}, 3s);
  spinUntil([] {return false;}, 3500ms);
  const Eigen::Isometry3d here = trueBase();

  const auto response = callRelocalize();
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->success) << response->message;
  ASSERT_TRUE(spinUntil([&] {return sawStateMessage("global relocalization accepted");}, 30s))
    << last_state_message_;
  EXPECT_TRUE(settlesAt(here)) << mapToBaseError(here).first << " m";
  EXPECT_TRUE(stateIs("NORMAL"));
}

// A LIO velocity fault is SUSPECT: the existing recovery (GICP from the last trusted
// map->odom against the current self map) brings it back. No LOST.
TEST_F(SelfMapNodeTest, VelocityFaultGoesSuspectAndRecoversAgainstTheSelfMap)
{
  startMapping(planar(2.0, 2.0, 0.3));
  driveRoom(mappingLoop());
  spinUntil([&] {return selfMapStatus().keyframes >= 8;}, 3s);
  spinUntil([] {return false;}, 3500ms);

  // The pose sample jumps 3 m (velocity fault); the odom frame, and the scans in it,
  // did not move, so the last trusted map->odom still explains them.
  const Eigen::Isometry3d first_pose = planar(2.0, 2.0, 0.3);
  // Only the pose sample jumps, the robot stays where it is: the scans keep
  // seeing the scene from the unmoved position (trueBase() would follow the
  // glitch and shrink the view to a rank-2 corner, which no recovery can fix).
  const Eigen::Isometry3d unmoved_base = trueBase();
  scan_source_ = [this, unmoved_base] {
      return visibleFrom(map_, walls_, unmoved_base.translation().head<2>());
    };
  odom_to_base_ = odom_to_base_ * planar(3.0, 0.0, 0.0);
  ASSERT_TRUE(spinUntil([&] {return sawState("SUSPECT");}, 5s));
  // Output is held at the last trusted map->odom while SUSPECT.
  EXPECT_TRUE(mapToOdomNear(first_pose));
  ASSERT_TRUE(spinUntil([&] {return sawState("SUSPECT") && stateIs("NORMAL");}, 20s))
    << last_state_message_;
  EXPECT_FALSE(sawState("LOST"));
  EXPECT_TRUE(mapToOdomNear(first_pose));
}

TEST_F(RelocalizationNodeTest, ZeroLatencyLioRestartFreezeViaOdometryCallback)
{
  const Eigen::Isometry3d map_to_odom = planar(1.0, 0.5, 0.1);
  const Eigen::Isometry3d odom_to_base = planar(3.0, 2.0, 0.3);
  const Eigen::Isometry3d expected_map_to_base = map_to_odom * odom_to_base;
  startNode({
      {"spawn_prior.enabled", true},
      {"spawn_prior.red", std::vector<double>{
          expected_map_to_base.translation().x(), expected_map_to_base.translation().y(),
          yawOf(expected_map_to_base)}},
    });
  startDynamicLio(odom_to_base);
  world_map_to_odom_ = map_to_odom;
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(map_to_odom);}, 15s));
  // Let trusted_base_candidates_ fill past trusted_base_lag_.
  spinUntil([] {return false;}, 500ms);
  ASSERT_TRUE(spinUntil([&] {return odom_pub_->get_subscription_count() > 0;}, 5s));

  // Stop the periodic 50 Hz TF so only the odometry callback carries the restart.
  dynamic_lio_ = false;
  cloud_enabled_ = false;
  map_odom_tfs_.clear();
  jump_events_.clear();

  const rclcpp::Time t_reset = helper_->now();
  const builtin_interfaces::msg::Time t_reset_msg = t_reset;
  publishOdometry(Eigen::Isometry3d::Identity(), t_reset_msg);

  // Must freeze synchronously inside odometryCallback well before the 50 ms timer.
  ASSERT_TRUE(
    spinUntil([&] {return !map_odom_tfs_.empty() && !jump_events_.empty();}, 40ms));

  EXPECT_TRUE(stateIs("LOST"));
  bool saw_exact_reset_stamp = false;
  for (const auto & tf_msg : map_odom_tfs_) {
    const Eigen::Isometry3d tf_pose = tf2::transformToEigen(tf_msg.transform);
    const Eigen::Isometry3d old_err = map_to_odom.inverse() * tf_pose;
    // No post-restart TF may emit the old map->odom (which would teleport map->base).
    if (rclcpp::Time(tf_msg.header.stamp) == t_reset) {
      saw_exact_reset_stamp = true;
      const Eigen::Isometry3d frozen_err = expected_map_to_base.inverse() * tf_pose;
      EXPECT_LT(frozen_err.translation().head<2>().norm(), 0.05);
      EXPECT_LT(std::abs(yawOf(frozen_err)), 0.02);
      EXPECT_GT(old_err.translation().head<2>().norm(), 1.0);
    }
  }
  EXPECT_TRUE(saw_exact_reset_stamp);

  ASSERT_FALSE(jump_events_.empty());
  EXPECT_TRUE(jump_events_.front().lio_restarted);
  EXPECT_FALSE(jump_events_.front().pose_trusted);
  EXPECT_GT(jump_events_.front().jump_translation_m, 1.0F);
  EXPECT_GE(jump_events_.front().lio_epoch, 1U);
}

TEST_F(RelocalizationNodeTest, SingleStepSpuriousGicpJumpRejectedDuringTracking)
{
  startNode({
      {"observability.min_sigma_xy", 0.10},
      {"estimator.q_xy_per_m", 0.5},
      {"estimator.q_xy_per_s", 0.5},
      {"estimator.max_correction_translation_m", 1.5},
      {"max_tracking_step_translation", 0.25},
      {"max_tracking_step_yaw", 0.20},
      {"tracking_jump_confirm_count", 2},
      {"jump_event_translation_thresh", 0.15},
    });
  startDynamicLio(Eigen::Isometry3d::Identity());
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(planar(0, 0, 0));}, 15s));

  // Flush initial accumulated cloud and disable automatic cloud timer for deterministic cycles.
  cloud_enabled_ = false;
  spinUntil([] {return false;}, 650ms);

  // Move LIO slightly so estimator P grows enough for a 0.40 m shift to pass NIS,
  // while still exceeding max_tracking_step_translation (0.25 m).
  // Keep dynamic_lio_ true so publishCloud() stamps scans with last_lio_stamp_
  // (instead of now() - 10s), and publish an up-to-date odom->base TF before each cloud.
  odom_to_base_ = planar(1.0, 0.0, 0.0);
  spinUntil([] {return false;}, 100ms);

  jump_events_.clear();
  status_true_ = 0;
  status_false_ = 0;

  // Single spurious scan match shifted by 0.40 m: must be suppressed!
  world_map_to_odom_ = planar(0.40, 0.0, 0.0);
  publishDynamicOdomToBase();
  publishCloud();
  ASSERT_TRUE(spinUntil([&] {return status_true_ + status_false_ >= 1;}, 3s));
  EXPECT_EQ(status_false_, 1);
  EXPECT_EQ(status_true_, 0);
  EXPECT_TRUE(mapToOdomNear(planar(0.0, 0.0, 0.0)));
  EXPECT_TRUE(jump_events_.empty());
  EXPECT_FALSE(sawState("SUSPECT"));
  EXPECT_FALSE(sawState("LOST"));

  // Next scan agrees with original pose: returns cleanly to NORMAL without jumping.
  world_map_to_odom_ = planar(0.0, 0.0, 0.0);
  publishDynamicOdomToBase();
  publishCloud();
  ASSERT_TRUE(spinUntil([&] {return status_true_ >= 1 && stateIs("NORMAL");}, 3s));
  EXPECT_TRUE(mapToOdomNear(planar(0.0, 0.0, 0.0)));
  EXPECT_TRUE(jump_events_.empty());

  // Two consecutive agreeing scans at +0.40 m: 1st held, 2nd confirmed and emits jump event.
  // Move LIO slightly again so estimator P reflects motion after the 0.0 m update above.
  odom_to_base_ = planar(2.0, 0.0, 0.0);
  spinUntil([] {return false;}, 100ms);
  status_true_ = 0;
  status_false_ = 0;
  world_map_to_odom_ = planar(0.40, 0.0, 0.0);
  publishDynamicOdomToBase();
  publishCloud();
  ASSERT_TRUE(spinUntil([&] {return status_false_ >= 1;}, 3s));
  EXPECT_TRUE(mapToOdomNear(planar(0.0, 0.0, 0.0)));
  EXPECT_TRUE(jump_events_.empty());

  publishDynamicOdomToBase();
  publishCloud();
  ASSERT_TRUE(spinUntil([&] {
    const auto tf = lookupMapToOdom();
    return status_true_ >= 1 && !jump_events_.empty() && tf.has_value() &&
           tf->transform.translation.x > 0.15;
  }, 3s));
  const auto tf = lookupMapToOdom();
  ASSERT_TRUE(tf.has_value());
  EXPECT_GT(tf->transform.translation.x, 0.15);
  ASSERT_EQ(jump_events_.size(), 1U);
  EXPECT_FALSE(jump_events_.front().lio_restarted);
  EXPECT_TRUE(jump_events_.front().pose_trusted);
  EXPECT_GT(jump_events_.front().jump_translation_m, 0.15F);
}

TEST_F(RelocalizationNodeTest, RelocJumpEventRespectsThresholds)
{
  startNode({
      {"observability.min_sigma_xy", 0.15},
      {"estimator.q_xy_per_m", 0.5},
      {"jump_event_translation_thresh", 0.15},
      {"jump_event_yaw_thresh", 0.15},
    });
  startDynamicLio(Eigen::Isometry3d::Identity());
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(planar(0, 0, 0));}, 15s));

  cloud_enabled_ = false;
  spinUntil([] {return false;}, 650ms);
  odom_to_base_ = planar(1.5, 0.0, 0.0);
  spinUntil([] {return false;}, 100ms);
  jump_events_.clear();
  status_true_ = 0;

  // Small 0.08 m shift (< 0.15 m): accepted without emitting RelocJumpEvent.
  world_map_to_odom_ = planar(0.08, 0.0, 0.0);
  publishCloud();
  ASSERT_TRUE(spinUntil([&] {return status_true_ >= 1;}, 3s));
  EXPECT_TRUE(jump_events_.empty());

  // Large recovery from LOST -> NORMAL (> 0.15 m): emits RelocJumpEvent with pose_trusted=true.
  odom_to_base_ = Eigen::Isometry3d::Identity();
  publishDynamicOdomToBase();
  ASSERT_TRUE(spinUntil([&] {return stateIs("LOST");}, 5s));
  jump_events_.clear();

  const Eigen::Isometry3d recovered = planar(4.0, 1.5, 0.3);
  world_map_to_odom_ = recovered;
  ASSERT_TRUE(spinUntil([&] {return initial_pose_pub_->get_subscription_count() > 0;}, 5s));
  publishInitialPose(recovered);
  cloud_enabled_ = true;
  ASSERT_TRUE(spinUntil([&] {return stateIs("NORMAL") && mapToOdomNear(recovered);}, 15s));

  ASSERT_FALSE(jump_events_.empty());
  EXPECT_FALSE(jump_events_.back().lio_restarted);
  EXPECT_TRUE(jump_events_.back().pose_trusted);
  EXPECT_GT(jump_events_.back().jump_translation_m, 0.15F);
}

}  // namespace
}  // namespace small_gicp_relocalization

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
