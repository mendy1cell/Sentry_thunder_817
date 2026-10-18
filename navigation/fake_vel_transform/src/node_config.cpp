// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include "node_config.hpp"

#include <stdexcept>
#include <string>
#include <variant>

namespace fake_vel_transform {

namespace {

RuntimeConfigResult resolve_config(rclcpp::Node &node) {
  const auto mode = node.declare_parameter<std::string>("mode", "");
  const auto static_spin = node.declare_parameter<double>("static_spin", 0.0);
  const auto forward =
      node.declare_parameter<bool>("forward_input_angular_z", true);
  if (mode == "bench_loopback") {
    return make_bench_config(
        {node.declare_parameter<std::string>("map_frame", ""),
         node.declare_parameter<std::string>("base_frame", ""),
         node.declare_parameter<double>("max_linear", 0.0),
         node.declare_parameter<double>("max_angular", 0.0),
         node.declare_parameter<double>("command_timeout", 0.0),
         node.declare_parameter<double>("reference_timeout", 0.0), static_spin,
         forward});
  }
  if (mode == "hardware_smoke") {
    const auto profile =
        node.declare_parameter<std::string>("profile_path", "");
    return load_hardware_config(profile, static_spin, forward);
  }
  return ProfileError{ProfileErrorCode::unsupported_mode, "mode"};
}

} // namespace

RuntimeConfig load_node_config(rclcpp::Node &node) {
  const auto result = resolve_config(node);
  if (std::holds_alternative<ProfileError>(result)) {
    const auto &configuration_error = std::get<ProfileError>(result);
    throw std::runtime_error("fake_vel_transform configuration rejected: " +
                             configuration_error.field);
  }
  bool use_sim_time = false;
  if (node.get_parameter("use_sim_time", use_sim_time) && use_sim_time) {
    throw std::runtime_error("fake_vel_transform use_sim_time must be false");
  }
  const RuntimeConfig base = std::get<RuntimeConfig>(result);
  const auto odometry_frame =
      node.declare_parameter<std::string>("odometry_frame", "");
  // Default false: the Nav2 command is already in base_link (the MPC rotates
  // world->base_link with the LIO yaw), so a second plan-heading rotation
  // would misdirect it. true restores the legacy fake-base policy.
  const auto plan_heading_rotation =
      node.declare_parameter<bool>("plan_heading_rotation", false);
  const TransformConfig &transform = base.transform;
  return RuntimeConfig{
      base.mode,
      TransformConfig{transform.map_frame,       transform.base_frame,
                      transform.max_linear,      transform.max_angular,
                      transform.command_timeout, transform.reference_timeout,
                      transform.static_spin,     transform.forward_input_angular_z,
                      odometry_frame.empty() ? transform.odometry_frame
                                             : odometry_frame,
                      plan_heading_rotation}};
}

} // namespace fake_vel_transform
