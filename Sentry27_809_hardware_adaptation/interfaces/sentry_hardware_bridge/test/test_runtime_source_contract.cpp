// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

#include <gtest/gtest.h>

namespace {

std::string contents(const std::filesystem::path &path) {
  std::ifstream input(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(input),
          std::istreambuf_iterator<char>()};
}

TEST(RuntimeSourceContract, MatchesNodeTopicModesAndSerialOwnership) {
  // Given: the node source and frozen launch-mode contract.
  const std::filesystem::path root(SENTRY_PACKAGE_SOURCE_PATH);
  const auto node = contents(root / "src/hardware_bridge_node.cpp");
  const auto main = contents(root / "src/hardware_bridge_main.cpp");
  const auto modes = contents(SENTRY_LAUNCH_MODES_PATH);

  // When: machine-consumed names and serial policies are inspected.
  const bool exact_node = node.find("hardware_bridge") != std::string::npos &&
                          main.find("HardwareBridgeNode") != std::string::npos;
  const bool exact_topic =
      node.find("/control/chassis_cmd_vel") != std::string::npos;
  const bool only_modes = node.find("bench_loopback") != std::string::npos &&
                          node.find("hardware_smoke") != std::string::npos &&
                          node.find("replay") == std::string::npos;
  const bool contract_owner =
      modes.find("mcu_writer: hardware_bridge") != std::string::npos &&
      modes.find("transport: pty") != std::string::npos &&
      modes.find("transport: profile_device") != std::string::npos;

  // Then: the runtime has one named writer path and no hidden command
  // publisher.
  EXPECT_TRUE(exact_node);
  EXPECT_TRUE(exact_topic);
  EXPECT_TRUE(only_modes);
  EXPECT_TRUE(contract_owner);
  EXPECT_EQ(node.find("create_publisher<geometry_msgs::msg::Twist"),
            std::string::npos);
}

} // namespace
