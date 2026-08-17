// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <cmath>
#include <cstdint>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace {

class ReplaySource : public rclcpp::Node {
public:
  ReplaySource() : Node("replay_source") {
    const double lidar_hz = this->declare_parameter<double>("lidar_hz", 10.0);
    const double imu_hz = this->declare_parameter<double>("imu_hz", 200.0);
    if (!(lidar_hz > 0.0) || !(imu_hz > 0.0) || lidar_hz > 1000.0 ||
        imu_hz > 2000.0) {
      throw std::runtime_error("replay_source: invalid rates");
    }
    lidar_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/sensors/lidar", rclcpp::SensorDataQoS());
    imu_publisher_ = this->create_publisher<sensor_msgs::msg::Imu>(
        "/sensors/imu", rclcpp::SensorDataQoS());
    lidar_timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / lidar_hz)),
        [this]() { this->publish_lidar(); });
    imu_timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / imu_hz)),
        [this]() { this->publish_imu(); });
  }

private:
  void publish_imu() {
    sensor_msgs::msg::Imu message;
    message.header.stamp = this->now();
    message.header.frame_id = "imu_link";
    message.linear_acceleration.x = 0.0;
    message.linear_acceleration.y = 0.0;
    message.linear_acceleration.z = 9.7946;
    imu_publisher_->publish(message);
  }

  void publish_lidar() {
    sensor_msgs::msg::PointCloud2 message;
    message.header.stamp = this->now();
    message.header.frame_id = "lidar_link";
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
    constexpr std::uint32_t point_count = 1024U;
    message.width = point_count;
    modifier.resize(point_count);
    sensor_msgs::PointCloud2Iterator<float> x(message, "x");
    sensor_msgs::PointCloud2Iterator<float> y(message, "y");
    sensor_msgs::PointCloud2Iterator<float> z(message, "z");
    sensor_msgs::PointCloud2Iterator<float> intensity(message, "intensity");
    sensor_msgs::PointCloud2Iterator<float> time(message, "time");
    for (std::uint32_t i = 0U; i < point_count;
         ++i, ++x, ++y, ++z, ++intensity, ++time) {
      const double angle = 2.0 * M_PI * static_cast<double>(i % 64U) / 64.0;
      const double radius = 5.0 + 0.25 * std::sin(3.0 * angle) +
                            0.13 * std::cos(7.0 * angle);
      *x = static_cast<float>(radius * std::cos(angle));
      *y = static_cast<float>(radius * std::sin(angle));
      *z = 0.5F + static_cast<float>(i / 64U) * 0.12F +
           static_cast<float>(0.2 * std::sin(angle) + 0.04 * std::cos(3.0 * angle));
      *intensity = 1.0F;
      *time = static_cast<float>(i) / 10240.0F;
    }
    lidar_publisher_->publish(message);
  }

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
  rclcpp::TimerBase::SharedPtr lidar_timer_;
  rclcpp::TimerBase::SharedPtr imu_timer_;
};

} // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ReplaySource>());
  rclcpp::shutdown();
  return 0;
}
