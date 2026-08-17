// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <cstdio>
#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "sentry_hardware_bridge/hardware_bridge_node.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<sentry_hardware_bridge::HardwareBridgeNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception &error) {
    std::fprintf(stderr, "hardware_bridge: %s\n", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
