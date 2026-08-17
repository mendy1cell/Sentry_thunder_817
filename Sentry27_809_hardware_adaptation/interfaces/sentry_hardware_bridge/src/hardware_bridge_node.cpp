// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include "sentry_hardware_bridge/hardware_bridge_node.hpp"

#include <chrono>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>

#include "runtime_config_numeric.hpp"
#include "sentry_hardware_bridge/runtime_config.hpp"
#include "sentry_hardware_bridge/transport.hpp"

namespace sentry_hardware_bridge {
namespace {

RuntimeConfig runtime_config(rclcpp::Node &node) {
  const auto mode = node.declare_parameter<std::string>("mode", "");
  const auto result = [&node, &mode]() -> RuntimeConfigResult {
    if (mode == "bench_loopback") {
      const auto device =
          node.declare_parameter<std::string>("device_path", "");
      const auto watchdog =
          node.declare_parameter<double>("watchdog_timeout", 0.0);
      const auto linear = node.declare_parameter<double>("linear_limit", 0.0);
      const auto angular = node.declare_parameter<double>("angular_limit", 0.0);
      return make_bench_config({device, watchdog, linear, angular});
    }
    if (mode == "hardware_smoke") {
      const auto profile =
          node.declare_parameter<std::string>("profile_path", "");
      return load_hardware_config(profile);
    }
    return ConfigError{ConfigErrorCode::unsupported_mode, "mode"};
  }();
  if (std::holds_alternative<ConfigError>(result)) {
    const auto &configuration_error = std::get<ConfigError>(result);
    throw std::runtime_error("hardware bridge configuration rejected: " +
                             configuration_error.field);
  }
  return std::get<RuntimeConfig>(result);
}

diagnostic_msgs::msg::KeyValue value(std::string key, std::string content) {
  diagnostic_msgs::msg::KeyValue output;
  output.key = std::move(key);
  output.value = std::move(content);
  return output;
}

std::optional<ChassisTwist>
checked_command(const geometry_msgs::msg::Twist &message) {
  const auto linear_x = detail::checked_float(message.linear.x);
  const auto linear_y = detail::checked_float(message.linear.y);
  const auto linear_z = detail::checked_float(message.linear.z);
  const auto angular_x = detail::checked_float(message.angular.x);
  const auto angular_y = detail::checked_float(message.angular.y);
  const auto angular_z = detail::checked_float(message.angular.z);
  if (!linear_x || !linear_y || !linear_z || !angular_x || !angular_y ||
      !angular_z) {
    return std::nullopt;
  }
  return ChassisTwist{{*linear_x},  {*linear_y},  {*linear_z},
                      {*angular_x}, {*angular_y}, {*angular_z}};
}

} // namespace

HardwareBridgeNode::HardwareBridgeNode(const rclcpp::NodeOptions &options)
    : Node("hardware_bridge", options) {
  auto config = runtime_config(*this);
  auto opened = open_posix_serial(config);
  if (std::holds_alternative<TransportError>(opened)) {
    throw std::runtime_error("hardware bridge serial open rejected");
  }
  auto transport = std::move(std::get<std::unique_ptr<FrameTransport>>(opened));
  core_ = std::make_unique<BridgeCore>(std::move(config), std::move(transport));
  if (!core_->start(std::chrono::steady_clock::now())) {
    throw std::runtime_error("hardware bridge startup zero failed");
  }

  diagnostics_publisher_ =
      create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
          "/diagnostics", rclcpp::QoS(10).reliable());
  callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions subscription_options;
  subscription_options.callback_group = callback_group_;
  command_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "/control/chassis_cmd_vel", rclcpp::QoS(10).reliable(),
      [this](const geometry_msgs::msg::Twist &message) {
        command_callback(message);
      },
      subscription_options);
  timer_ = create_wall_timer(
      std::chrono::milliseconds(5), [this]() { timer_callback(); },
      callback_group_);
  last_diagnostics_ = std::chrono::steady_clock::now();
  RCLCPP_INFO(get_logger(), "hardware bridge active");
}

HardwareBridgeNode::~HardwareBridgeNode() {
  if (core_) {
    core_->shutdown();
  }
}

BridgeSnapshot HardwareBridgeNode::bridge_snapshot() const {
  return core_->snapshot();
}

void HardwareBridgeNode::command_callback(
    const geometry_msgs::msg::Twist &message) {
  const auto command = checked_command(message);
  if (command) {
    core_->handle_command(*command, std::chrono::steady_clock::now());
  } else {
    const auto invalid = std::numeric_limits<float>::quiet_NaN();
    core_->handle_command(
        ChassisTwist{{invalid}, {0.0F}, {0.0F}, {0.0F}, {0.0F}, {0.0F}},
        std::chrono::steady_clock::now());
  }
  log_stop_transition(core_->snapshot());
}

void HardwareBridgeNode::timer_callback() {
  const auto now = std::chrono::steady_clock::now();
  core_->tick(now);
  const auto snapshot = core_->snapshot();
  log_stop_transition(snapshot);
  if (snapshot.state == BridgeState::stopped) {
    // Latched stop diagnostics: publish the transition immediately, then at
    // most 1 Hz — never once per 5 ms tick.
    if (stop_diagnostics_published_ &&
        now - last_diagnostics_ < std::chrono::milliseconds(1000)) {
      return;
    }
    publish_diagnostics(snapshot);
    last_diagnostics_ = now;
    stop_diagnostics_published_ = true;
    return;
  }
  if (now - last_diagnostics_ >= std::chrono::milliseconds(100)) {
    publish_diagnostics(snapshot);
    last_diagnostics_ = now;
  }
}

void HardwareBridgeNode::publish_diagnostics(const BridgeSnapshot &snapshot) {
  diagnostic_msgs::msg::DiagnosticArray message;
  message.header.stamp = now();
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "hardware_bridge";
  status.hardware_id = "sentry_mcu";
  status.level = snapshot.state == BridgeState::active
                     ? diagnostic_msgs::msg::DiagnosticStatus::OK
                     : diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  status.message = snapshot.state == BridgeState::active ? "active" : "stopped";
  status.values = {
      value("link_status",
            snapshot.state == BridgeState::active ? "active" : "closed"),
      value("codec_status",
            snapshot.parser.malformed_frames == 0U ? "ok" : "errors_observed"),
      value("watchdog_status", snapshot.stop_reason == StopReason::watchdog
                                   ? "expired_stopped"
                                   : "armed"),
      value("referee_publication", "blocked_unsupported_fields"),
      value("rx_frames", std::to_string(snapshot.parser.rx_frames)),
      value("malformed_frames",
            std::to_string(snapshot.parser.malformed_frames)),
      value("unknown_bytes", std::to_string(snapshot.parser.unknown_bytes)),
      value("tx_echoes", std::to_string(snapshot.parser.tx_echoes)),
      value("truncated_frames",
            std::to_string(snapshot.parser.truncated_frames)),
      value("command_frames", std::to_string(snapshot.bridge.command_frames)),
      value("safety_zero_attempts",
            std::to_string(snapshot.bridge.safety_zero_attempts)),
      value("hp_unavailable", std::to_string(snapshot.bridge.hp_unavailable))};
  message.status.push_back(std::move(status));
  diagnostics_publisher_->publish(message);
}

void HardwareBridgeNode::log_stop_transition(const BridgeSnapshot &snapshot) {
  if (snapshot.state == BridgeState::stopped && !stop_logged_) {
    RCLCPP_ERROR(get_logger(), "hardware bridge permanently stopped reason=%u",
                 static_cast<unsigned int>(snapshot.stop_reason));
    stop_logged_ = true;
  }
}

} // namespace sentry_hardware_bridge
