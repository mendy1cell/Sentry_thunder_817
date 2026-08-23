// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

namespace {

// Forwards the canonical navigation command chain output
// (/control/nav_cmd_vel, published by nav2 velocity_smoother) onto the
// gz-simulation chassis input (/cmd_vel_chassis, bridged ROS->gz by
// gz_livox_simulation). Sim navigation mode only; the hardware chain uses
// fake_vel_transform + hardware_bridge instead.
class NavCmdRelay : public rclcpp::Node {
public:
  NavCmdRelay() : Node("nav_cmd_relay") {
    publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(
        "/cmd_vel_chassis", rclcpp::QoS(10).reliable());
    subscription_ =
        this->create_subscription<geometry_msgs::msg::Twist>(
            "/control/nav_cmd_vel", rclcpp::QoS(10).reliable(),
            [this](const geometry_msgs::msg::Twist::SharedPtr message) {
              publisher_->publish(*message);
            });
  }

private:
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
};

} // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NavCmdRelay>());
  rclcpp::shutdown();
  return 0;
}
