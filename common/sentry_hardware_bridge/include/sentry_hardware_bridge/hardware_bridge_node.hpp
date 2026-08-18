// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef SENTRY_HARDWARE_BRIDGE__HARDWARE_BRIDGE_NODE_HPP_
#define SENTRY_HARDWARE_BRIDGE__HARDWARE_BRIDGE_NODE_HPP_

#include <chrono>
#include <memory>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

#include "sentry_hardware_bridge/bridge_core.hpp"

namespace sentry_hardware_bridge {

class HardwareBridgeNode final : public rclcpp::Node {
public:
  explicit HardwareBridgeNode(
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
  ~HardwareBridgeNode() override;
  BridgeSnapshot bridge_snapshot() const;

private:
  void command_callback(const geometry_msgs::msg::Twist &message);
  void timer_callback();
  void publish_diagnostics(const BridgeSnapshot &snapshot);
  void log_stop_transition(const BridgeSnapshot &snapshot);

  std::unique_ptr<BridgeCore> core_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr
      command_subscription_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
      diagnostics_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  std::chrono::steady_clock::time_point last_diagnostics_{};
  bool stop_logged_{false};
  bool stop_diagnostics_published_{false};
};

} // namespace sentry_hardware_bridge

#endif
