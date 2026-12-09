// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef SENTRY_HARDWARE_BRIDGE__HARDWARE_BRIDGE_NODE_HPP_
#define SENTRY_HARDWARE_BRIDGE__HARDWARE_BRIDGE_NODE_HPP_

#include <chrono>
#include <memory>

#include <auto_aim_interfaces/msg/gimbal_cmd.hpp>
#include <auto_aim_interfaces/msg/gimbal_state.hpp>
#include <auto_aim_interfaces/msg/target.hpp>
#include <auto_aim_interfaces/msg/vision_state.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rm_decision_interfaces/msg/all_robot_hp.hpp>
#include <rm_decision_interfaces/msg/game_status.hpp>
#include <rm_decision_interfaces/msg/robot_control.hpp>
#include <rm_decision_interfaces/msg/robot_status.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker.hpp>

#include "sentry_hardware_bridge/bridge_core.hpp"
#include "sentry_hardware_bridge/chassis_calibration.hpp"
#include "sentry_hardware_bridge/shm_vision_link.hpp"

namespace sentry_hardware_bridge {

class HardwareBridgeNode final : public rclcpp::Node {
public:
  explicit HardwareBridgeNode(
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
  ~HardwareBridgeNode() override;
  BridgeSnapshot bridge_snapshot() const;

private:
  void command_callback(const geometry_msgs::msg::Twist &message);
  void vision_target_callback(const auto_aim_interfaces::msg::Target &message,
                              const rclcpp::MessageInfo &info);
  void publish_shm_selected_target();
  void rune_command_callback(const auto_aim_interfaces::msg::GimbalCmd &message);
  void robot_control_callback(
      const rm_decision_interfaces::msg::RobotControl &message);
  void publish_uplink(const Packet &packet);
  void timer_callback();
  void publish_diagnostics(const BridgeSnapshot &snapshot);
  void log_stop_transition(const BridgeSnapshot &snapshot);

  using WheelOdomMsg = geometry_msgs::msg::TwistWithCovarianceStamped;
  std::unique_ptr<BridgeCore> core_;
  // Optional shared-memory link to the AutoAim vision process (null = off).
  std::unique_ptr<ShmVisionLink> shm_link_;
  rclcpp::Publisher<auto_aim_interfaces::msg::Target>::SharedPtr
      shm_target_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr
      command_subscription_;
  rclcpp::Subscription<auto_aim_interfaces::msg::Target>::SharedPtr
      vision_target_subscription_;
  rclcpp::Subscription<auto_aim_interfaces::msg::GimbalCmd>::SharedPtr
      rune_command_subscription_;
  rclcpp::Subscription<rm_decision_interfaces::msg::RobotControl>::SharedPtr
      robot_control_subscription_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
      diagnostics_publisher_;
  rclcpp::Publisher<auto_aim_interfaces::msg::VisionState>::SharedPtr
      vision_state_publisher_;
  rclcpp::Publisher<auto_aim_interfaces::msg::GimbalState>::SharedPtr
      gimbal_state_publisher_;
  rclcpp::Publisher<rm_decision_interfaces::msg::AllRobotHP>::SharedPtr
      all_robot_hp_publisher_;
  rclcpp::Publisher<rm_decision_interfaces::msg::RobotStatus>::SharedPtr
      robot_status_publisher_;
  rclcpp::Publisher<rm_decision_interfaces::msg::GameStatus>::SharedPtr
      game_status_publisher_;
  // Null when the publish_wheel_odom parameter is false (default).
  rclcpp::Publisher<WheelOdomMsg>::SharedPtr wheel_odom_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
      aiming_point_publisher_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  std::chrono::steady_clock::time_point last_diagnostics_{};
  double timestamp_offset_{0.0};
  ChassisCalibration calibration_;
  bool stop_logged_{false};
  bool stop_diagnostics_published_{false};
  bool watchdog_logged_{false};
};

} // namespace sentry_hardware_bridge

#endif
