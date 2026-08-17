// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <cmath>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

namespace {

class TestCommandSource : public rclcpp::Node {
public:
  TestCommandSource() : Node("test_command_source") {
    linear_x_ = this->declare_parameter<double>("linear_x", 0.5);
    linear_y_ = this->declare_parameter<double>("linear_y", 0.0);
    angular_z_ = this->declare_parameter<double>("angular_z", 0.0);
    period_ms_ = this->declare_parameter<int>("period_ms", 50);
    if (period_ms_ <= 0 || !std::isfinite(linear_x_) ||
        !std::isfinite(linear_y_) || !std::isfinite(angular_z_)) {
      throw std::runtime_error(
          "test_command_source: invalid synthetic fixture");
    }
    publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(
        "/control/nav_cmd_vel", rclcpp::QoS(10).reliable());
    timer_ = this->create_wall_timer(std::chrono::milliseconds(period_ms_),
                                     [this]() { this->publish_command(); });
  }

private:
  void publish_command() {
    geometry_msgs::msg::Twist message;
    message.linear.x = linear_x_;
    message.linear.y = linear_y_;
    message.angular.z = angular_z_;
    publisher_->publish(message);
  }

  double linear_x_;
  double linear_y_;
  double angular_z_;
  int period_ms_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TestCommandSource>());
  rclcpp::shutdown();
  return 0;
}
