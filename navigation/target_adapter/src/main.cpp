// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <rclcpp/rclcpp.hpp>

#include "target_adapter/target_adapter_node.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<target_adapter::TargetAdapterNode>());
  rclcpp::shutdown();
  return 0;
}
