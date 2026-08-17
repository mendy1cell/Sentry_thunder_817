// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef FAKE_VEL_TRANSFORM__SRC__NODE_CONFIG_HPP_
#define FAKE_VEL_TRANSFORM__SRC__NODE_CONFIG_HPP_

#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "fake_vel_transform/profile_config.hpp"

namespace fake_vel_transform {

// Reads mode/limits/profile parameters from the node and returns the validated
// runtime configuration, or throws std::runtime_error before any publisher,
// subscription, or ownership side effect.
RuntimeConfig load_node_config(rclcpp::Node &node);

} // namespace fake_vel_transform

#endif
