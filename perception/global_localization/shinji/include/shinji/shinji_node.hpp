#pragma once
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <pcl_conversions/pcl_conversions.h>

#include <std_srvs/srv/empty.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <shinji/shinji.hpp>

#include <condition_variable>
#include <mutex>
#include <stop_token>
#include <thread>

namespace shinji {

class ShinjiNode : public rclcpp::Node {
public:
  explicit ShinjiNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions()) : rclcpp::Node("shinji", options) {
    const std::string config_file = this->declare_parameter<std::string>("config_file", "");
    if (config_file.empty()) {
      RCLCPP_ERROR(this->get_logger(), "config_file parameter is empty!");
      return;
    }

    shinji_ = std::make_unique<shinji::Shinji>();
    shinji_->initialize(config_file);

    setupConfigurations();

    pointcloud_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic_, rclcpp::SensorDataQoS(),
      std::bind(&ShinjiNode::pointcloudCallback, this, std::placeholders::_1));

    transform_publisher_ = this->create_publisher<geometry_msgs::msg::TransformStamped>(
      "/shinji/result", rclcpp::QoS(5));

    server_ = this->create_service<std_srvs::srv::Empty>(
      "/shinji/query",
      std::bind(&ShinjiNode::serviceCallback, this, std::placeholders::_1, std::placeholders::_2));

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    if (publish_map2odom_tf_) {
      tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
      tf_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        [this]() {
          std::lock_guard<std::mutex> lock(tf_mutex_);
          tf_msg_.header.stamp = this->now();
          tf_broadcaster_->sendTransform(tf_msg_);
        });
    }

    query_worker_ = std::jthread([this](std::stop_token stop_token) { queryWorkerLoop(stop_token); });

    RCLCPP_INFO(this->get_logger(), "ShinjiNode initialized.");
  }

  // Joins the query worker BEFORE any member teardown so the worker can never
  // touch shinji_/publishers while they are being destroyed (the previous
  // detached thread captured this and raced the destructor).
  ~ShinjiNode() override {
    if (query_worker_.joinable()) {
      query_worker_.request_stop();
      query_request_cv_.notify_all();
      query_worker_.join();
    }
  }

#ifdef SHINJI_TEST_QUERY_HOOK
  // Test-only seam for the query lifetime tests (deterministic in-flight
  // detection via the core counters).
  const shinji::Shinji& test_core() const { return *shinji_; }
#endif

private:
  void setupConfigurations() {
    const auto& config = shinji_->config_server();
    cloud_topic_ = config->ros.cloud_topic;
    globalmap_frame_ = config->ros.globalmap_frame;
    lidar_odom_frame_ = config->ros.lidar_odom_frame;
    lidar_base_frame_ = config->ros.lidar_base_frame;
    publish_map2odom_tf_ = config->ros.publish_map2odom_tf;
    transformation_needed_ = config->common.transformation_needed;
    tf_listen_timeout_ = config->ros.tf_listen_timeout;

    tf_msg_.header.frame_id = globalmap_frame_;
    tf_msg_.child_frame_id = lidar_odom_frame_;
    tf_msg_.transform.rotation.w = 1.0;
  }

  void pointcloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();

    if (transformation_needed_) {
      try {
        const rclcpp::Time stamp(msg->header.stamp);
        auto tf = tf_buffer_->lookupTransform(
          lidar_odom_frame_, lidar_base_frame_, stamp,
          rclcpp::Duration::from_seconds(tf_listen_timeout_));

        pose.translation() << tf.transform.translation.x,
                               tf.transform.translation.y,
                               tf.transform.translation.z;
        pose.rotate(Eigen::Quaterniond(
          tf.transform.rotation.w,
          tf.transform.rotation.x,
          tf.transform.rotation.y,
          tf.transform.rotation.z));
      } catch (const tf2::TransformException& ex) {
        RCLCPP_WARN(this->get_logger(), "Transform lookup failed: %s", ex.what());
        return;
      }
    }

    pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>());
    pcl::fromROSMsg(*msg, *cloud);

    shinji_->insert_frame(pose, cloud);
  }

  void publishTransform(const rclcpp::Time& stamp, const Eigen::Isometry3d& pose) {
    geometry_msgs::msg::TransformStamped msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = globalmap_frame_;
    msg.child_frame_id = lidar_odom_frame_;

    msg.transform.translation.x = pose.translation().x();
    msg.transform.translation.y = pose.translation().y();
    msg.transform.translation.z = pose.translation().z();

    Eigen::Quaterniond quat(pose.rotation());
    msg.transform.rotation.x = quat.x();
    msg.transform.rotation.y = quat.y();
    msg.transform.rotation.z = quat.z();
    msg.transform.rotation.w = quat.w();

    transform_publisher_->publish(msg);

    if (publish_map2odom_tf_) {
      std::unique_lock<std::mutex> lock(tf_mutex_, std::try_to_lock);
      if (lock.owns_lock()) {
        tf_msg_ = msg;
      }
    }
  }

  void serviceCallback(
    const std::shared_ptr<std_srvs::srv::Empty::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Empty::Response> /*response*/) {
    // Only hand a request to the persistent worker; never run the multi-second
    // TEASER+GICP query on the executor thread.
    {
      std::lock_guard<std::mutex> lock(query_request_mutex_);
      if (query_request_state_ != QueryRequestState::kIdle) {
        RCLCPP_WARN(this->get_logger(), "Another alignment is running, skip this request!");
        return;
      }
      query_request_state_ = QueryRequestState::kRequested;
    }
    query_request_cv_.notify_one();
  }

  void queryWorkerLoop(std::stop_token stop_token) {
    while (!stop_token.stop_requested()) {
      std::unique_lock<std::mutex> lock(query_request_mutex_);
      query_request_cv_.wait(lock, stop_token, [this, stop_token] {
        return query_request_state_ != QueryRequestState::kIdle || stop_token.stop_requested();
      });
      if (stop_token.stop_requested()) {
        break;
      }
      query_request_state_ = QueryRequestState::kRunning;
      lock.unlock();

      const auto result = shinji_->try_request();
      if (result) {
        publishTransform(this->now(), result.data.pose);
      }

      lock.lock();
      query_request_state_ = QueryRequestState::kIdle;
    }
  }

private:
  enum class QueryRequestState { kIdle, kRequested, kRunning };

  // Declared before shinji_ so, absent the destructor-body join, the worker
  // member would be destroyed AFTER shinji_ (reverse declaration order); the
  // authoritative guarantee is the join in ~ShinjiNode().
  QueryRequestState query_request_state_{QueryRequestState::kIdle};
  std::mutex query_request_mutex_;
  std::condition_variable_any query_request_cv_;
  std::jthread query_worker_;

  std::unique_ptr<shinji::Shinji> shinji_;

  std::string cloud_topic_;
  std::string globalmap_frame_;
  std::string lidar_odom_frame_;
  std::string lidar_base_frame_;
  bool publish_map2odom_tf_{false};
  bool transformation_needed_{false};
  double tf_listen_timeout_{0.1};

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_subscriber_;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr transform_publisher_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr server_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
  geometry_msgs::msg::TransformStamped tf_msg_;
  std::mutex tf_mutex_;
};

}  // namespace shinji
