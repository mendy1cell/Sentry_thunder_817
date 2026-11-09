// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// Reset/map-save concurrency gate for the extracted Small Point LIO backend.
// Drives the node with synthetic velodyne PointCloud2 + IMU input and active
// PCD map output while resetting and saving concurrently, then asserts
// odometry resumes after the last reset. Run under TSAN (preferred) or ASAN;
// without a sanitizer the no-crash assertion is vacuous.

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

#include "lm/small_point_lio.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace {

using namespace std::chrono_literals;

constexpr char kLidarTopic[] = "/reset_concurrency_test/lidar";
constexpr char kImuTopic[] = "/reset_concurrency_test/imu";
constexpr char kOdometryTopic[] = "/reset_concurrency_test/odometry";
constexpr char kCloudTopic[] = "/reset_concurrency_test/cloud_registered";
constexpr char kLidarFrame[] = "lidar_link";
constexpr char kBaseFrame[] = "base_link";
constexpr double kMinDistance = 0.1;
constexpr double kMaxDistance = 60.0;

geometry_msgs::msg::TransformStamped baseToLidarTransform() {
  geometry_msgs::msg::TransformStamped tf;
  tf.header.frame_id = kBaseFrame;
  tf.child_frame_id = kLidarFrame;
  tf.transform.rotation.w = 1.0;
  return tf;
}

sensor_msgs::msg::Imu imuMessage(const rclcpp::Time& stamp) {
  sensor_msgs::msg::Imu message;
  message.header.stamp = stamp;
  message.header.frame_id = "imu_link";
  message.linear_acceleration.z = 9.7946;
  return message;
}

// Deterministic synthetic geometry: a 16-layer vertical ring (radius 5 m)
// plus a horizontal plane patch so the batch update has planar structure to
// match against. Same shape the replay fixture proved viable in the earlier
// ASAN runtime exercise.
sensor_msgs::msg::PointCloud2 lidarMessage(const rclcpp::Time& stamp) {
  sensor_msgs::msg::PointCloud2 message;
  message.header.stamp = stamp;
  message.header.frame_id = kLidarFrame;
  message.height = 1U;
  message.is_bigendian = false;
  message.is_dense = true;
  message.point_step = 20U;
  sensor_msgs::PointCloud2Modifier modifier(message);
  modifier.setPointCloud2Fields(
      5,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "intensity", 1, sensor_msgs::msg::PointField::FLOAT32,
      "time", 1, sensor_msgs::msg::PointField::FLOAT32);

  constexpr std::uint32_t ring_count = 64U * 16U;
  constexpr std::uint32_t plane_count = 31U * 31U;
  message.width = ring_count + plane_count;
  modifier.resize(message.width);
  sensor_msgs::PointCloud2Iterator<float> x(message, "x");
  sensor_msgs::PointCloud2Iterator<float> y(message, "y");
  sensor_msgs::PointCloud2Iterator<float> z(message, "z");
  sensor_msgs::PointCloud2Iterator<float> intensity(message, "intensity");
  sensor_msgs::PointCloud2Iterator<float> time(message, "time");

  std::uint32_t index = 0U;
  const double radius = 5.0;
  for (std::uint32_t i = 0U; i < ring_count;
       ++i, ++x, ++y, ++z, ++intensity, ++time) {
    const double angle =
        2.0 * M_PI * static_cast<double>(i % 64U) / 64.0;
    *x = static_cast<float>(radius * std::cos(angle));
    *y = static_cast<float>(radius * std::sin(angle));
    *z = 0.5F + static_cast<float>(i / 64U) * 0.12F;
    *intensity = 1.0F;
    // Velodyne adapter interprets the time field as MICROSECONDS since the
    // header stamp; spread points across the full 100 ms scan period so the
    // batch splitter (1 ms interval) and the dense/imu merge see a realistic
    // interleave.
    *time = static_cast<float>(index) * 50.0F;
    ++index;
  }
  for (std::uint32_t i = 0U; i < plane_count;
       ++i, ++x, ++y, ++z, ++intensity, ++time) {
    const double px = -1.5 + 0.1 * static_cast<double>(i % 31U);
    const double py = -1.5 + 0.1 * static_cast<double>(i / 31U);
    *x = static_cast<float>(px);
    *y = static_cast<float>(py);
    *z = 0.5F;
    *intensity = 1.0F;
    *time = static_cast<float>(index) * 50.0F;
    ++index;
  }
  return message;
}

class ResetConcurrencyFixture {
public:
  void SetUp() {
    rclcpp::init(0, nullptr);
    char tmpl[] = "/tmp/small_point_lio_reset_test_XXXXXX";
    output_dir_ = ::mkdtemp(tmpl);
    ::setenv("SENTRY27_LIO_OUTPUT_DIR", output_dir_.c_str(), 1);
    std::filesystem::create_directories(
        std::filesystem::path(output_dir_) / "pcd");

    node_ = std::make_shared<rclcpp::Node>(
        "reset_concurrency_test",
        rclcpp::NodeOptions().parameter_overrides(parameters()));
    lio_ = std::make_unique<rose_nav::lm::SmallPointLIO>(*node_);

    imu_pub_ = node_->create_publisher<sensor_msgs::msg::Imu>(
        kImuTopic, rclcpp::SensorDataQoS());
    lidar_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
        kLidarTopic, rclcpp::SensorDataQoS());
    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        kOdometryTopic, rclcpp::QoS(10).reliable(),
        [this](const nav_msgs::msg::Odometry::SharedPtr) {
          odom_count_.fetch_add(1, std::memory_order_relaxed);
        });
    reset_client_ = node_->create_client<std_srvs::srv::Trigger>(
        "/localization/reset");
    save_client_ = node_->create_client<std_srvs::srv::Trigger>(
        "/localization/save_map");
    tf_broadcaster_ =
        std::make_shared<tf2_ros::StaticTransformBroadcaster>(node_);

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    executor_thread_ = std::thread([this]() { executor_->spin(); });
  }

  void TearDown() {
    if (executor_) {
      executor_->cancel();
      if (executor_thread_.joinable()) {
        executor_thread_.join();
      }
    }
    lio_.reset();
    node_.reset();
    rclcpp::shutdown();
    if (!output_dir_.empty()) {
      std::filesystem::remove_all(output_dir_);
    }
  }

  int odomCount() const {
    return odom_count_.load(std::memory_order_relaxed);
  }

  bool servicesReady() const {
    return reset_client_->service_is_ready() &&
           save_client_->service_is_ready();
  }

  bool waitForServices(std::chrono::seconds timeout) const {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (servicesReady()) {
        return true;
      }
      std::this_thread::sleep_for(50ms);
    }
    return servicesReady();
  }

  void streamInputs(std::chrono::seconds duration) {
    const auto start = std::chrono::steady_clock::now();
    auto imu_next = start;
    auto lidar_next = start;
    const auto imu_period =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(1.0 / 200.0));
    const auto lidar_period =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(0.1));
    while (std::chrono::steady_clock::now() - start < duration) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= imu_next) {
        imu_pub_->publish(imuMessage(node_->now()));
        imu_next += imu_period;
      }
      if (now >= lidar_next) {
        lidar_pub_->publish(lidarMessage(node_->now()));
        tf_broadcaster_->sendTransform(baseToLidarTransform());
        lidar_next += lidar_period;
      }
      std::this_thread::sleep_for(2ms);
    }
  }

  void runConcurrentPhase(std::chrono::seconds duration,
                          std::vector<int>* reset_results,
                          std::vector<int>* save_results) {
    const auto start = std::chrono::steady_clock::now();
    auto reset_next = start;
    auto save_next = start + 500ms;
    const auto second = std::chrono::seconds(1);
    while (std::chrono::steady_clock::now() - start < duration) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= reset_next) {
        auto future = reset_client_->async_send_request(
            std::make_shared<std_srvs::srv::Trigger::Request>());
        if (future.wait_for(1s) == std::future_status::ready) {
          reset_results->push_back(
              future.get()->success ? 1 : 0);
        }
        reset_next += second;
      }
      if (now >= save_next) {
        auto future = save_client_->async_send_request(
            std::make_shared<std_srvs::srv::Trigger::Request>());
        if (future.wait_for(1s) == std::future_status::ready) {
          // The map is wiped by every reset, and the filter needs ~1 s of input
          // to initialise again, so a save that lands between a reset and the
          // first new map point is correctly refused with "pcd map is empty"
          // (added 2026-10-18). That is an accepted answer here; what must
          // never happen is a hang, a crash or any other failure.
          const auto response = future.get();
          save_results->push_back(
              response->success || response->message == "pcd map is empty" ? 1 : 0);
        }
        save_next += second;
      }
      std::this_thread::sleep_for(50ms);
    }
  }

private:
  static std::vector<rclcpp::Parameter> parameters() {
    const std::string prefix = "small_point_lio.";
    return {
        rclcpp::Parameter(prefix + "lidar_type", "velodyne"),
        rclcpp::Parameter(prefix + "lidar_topic", std::string(kLidarTopic)),
        rclcpp::Parameter(prefix + "imu_topic", std::string(kImuTopic)),
        rclcpp::Parameter(prefix + "lidar_frame", std::string(kLidarFrame)),
        rclcpp::Parameter(prefix + "base_frame", std::string(kBaseFrame)),
        rclcpp::Parameter(prefix + "robot_base_frame", std::string(kBaseFrame)),
        rclcpp::Parameter(prefix + "world_frame", std::string("map")),
        rclcpp::Parameter(prefix + "odometry_topic",
                          std::string(kOdometryTopic)),
        rclcpp::Parameter(prefix + "cloud_topic", std::string(kCloudTopic)),
        rclcpp::Parameter(prefix + "odometry_depth", 10),
        rclcpp::Parameter(prefix + "cloud_depth", 1),
        rclcpp::Parameter(prefix + "publish_odom_path", false),
        rclcpp::Parameter(prefix + "publish_marker", false),
        rclcpp::Parameter(prefix + "robo_to_lidar_dynamic", false),
        rclcpp::Parameter(prefix + "save_pcd", true),
        rclcpp::Parameter(prefix + "batch_update", true),
        rclcpp::Parameter(prefix + "min_distance", kMinDistance),
        rclcpp::Parameter(prefix + "max_distance", kMaxDistance),
        rclcpp::Parameter(prefix + "space_downsample_leaf_size", 0.05),
        rclcpp::Parameter(prefix + "batch_interval", 0.001),
        rclcpp::Parameter(prefix + "point_filter_num", 1),
        rclcpp::Parameter(prefix + "gravity",
                          std::vector<double>{0.0, 0.0, 9.810}),
        rclcpp::Parameter(prefix + "fix_gravity_direction", true),
        rclcpp::Parameter(prefix + "check_satu", true),
        rclcpp::Parameter(prefix + "satu_acc", 3.0),
        rclcpp::Parameter(prefix + "satu_gyro", 35.0),
        rclcpp::Parameter(prefix + "acc_norm", 1.0),
        rclcpp::Parameter(prefix + "max_iter", 4),
        rclcpp::Parameter(prefix + "map_resolution", 0.1),
        rclcpp::Parameter(prefix + "init_map_size", 20),
        rclcpp::Parameter(prefix + "h_batch_threads", 4),
        rclcpp::Parameter(prefix + "extrinsic_est_en", false),
        rclcpp::Parameter(prefix + "extrinsic_T",
                          std::vector<double>{-0.011, -0.02329, 0.04412}),
        rclcpp::Parameter(
            prefix + "extrinsic_R",
            std::vector<double>{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0}),
        rclcpp::Parameter(prefix + "laser_point_cov", 0.01),
        rclcpp::Parameter(prefix + "imu_meas_acc_cov", 0.01),
        rclcpp::Parameter(prefix + "imu_meas_omg_cov", 0.01),
        rclcpp::Parameter(prefix + "velocity_cov", 20.0),
        rclcpp::Parameter(prefix + "acceleration_cov", 500.0),
        rclcpp::Parameter(prefix + "omg_cov", 1000.0),
        rclcpp::Parameter(prefix + "ba_cov", 0.0001),
        rclcpp::Parameter(prefix + "bg_cov", 0.0001),
        rclcpp::Parameter(prefix + "plane_threshold", 0.1),
        rclcpp::Parameter(prefix + "match_sqaured", 81.0),
    };
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<rose_nav::lm::SmallPointLIO> lio_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr save_client_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread executor_thread_;
  std::atomic<int> odom_count_{0};
  std::string output_dir_;
};

TEST(ResetConcurrency, StreamingResetAndSaveMapKeepsOdometryAlive) {
  ResetConcurrencyFixture fixture;
  fixture.SetUp();

  ASSERT_TRUE(fixture.waitForServices(15s))
      << "reset/save_map services never became ready";

  // Sanitizer builds run the estimator an order of magnitude slower than
  // real time; 30 s of streaming gives the init path (200 IMU samples +
  // init_map_size points) ample processed-input budget.
  fixture.streamInputs(30s);
  ASSERT_GT(fixture.odomCount(), 0)
      << "no odometry after 30 s of streaming input (fixture geometry "
         "failed to initialize the estimator)";

  std::vector<int> reset_results;
  std::vector<int> save_results;
  fixture.runConcurrentPhase(30s, &reset_results, &save_results);

  ASSERT_FALSE(reset_results.empty()) << "no reset request completed";
  ASSERT_FALSE(save_results.empty()) << "no save_map request completed";
  EXPECT_TRUE(std::all_of(reset_results.begin(), reset_results.end(),
                          [](int v) { return v == 1; }))
      << "some reset requests were not accepted";
  EXPECT_TRUE(std::all_of(save_results.begin(), save_results.end(),
                          [](int v) { return v == 1; }))
      << "some save_map requests were not accepted";

  const int before_resume = fixture.odomCount();
  fixture.streamInputs(6s);
  EXPECT_GT(fixture.odomCount(), before_resume)
      << "odometry did not resume within 6 s of streaming after the "
         "concurrent reset/save_map phase";

  fixture.TearDown();
}

}  // namespace
