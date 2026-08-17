// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace {

std::string contents(const std::filesystem::path &path) {
  std::ifstream input(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(input),
          std::istreambuf_iterator<char>()};
}

TEST(SourceContract,
     ProductionLibraryHasNoPackedCastIoRosOrSuppressionDependency) {
  // Given: the exact exported codec target headers and sources.
  const std::filesystem::path root(SENTRY_PACKAGE_SOURCE_PATH);
  const std::vector<std::filesystem::path> files{
      root / "include/sentry_hardware_bridge/byte_view.hpp",
      root / "include/sentry_hardware_bridge/crc.hpp",
      root / "include/sentry_hardware_bridge/decoder.hpp",
      root / "include/sentry_hardware_bridge/encoder.hpp",
      root / "include/sentry_hardware_bridge/mapping.hpp",
      root / "include/sentry_hardware_bridge/packets.hpp",
      root / "src/crc.cpp",
      root / "src/decoder.cpp",
      root / "src/decode_internal.hpp",
      root / "src/decode_rx.cpp",
      root / "src/decode_tx.cpp",
      root / "src/encoder.cpp",
      root / "src/encode_commands.cpp",
      root / "src/encode_internal.hpp",
      root / "src/encode_twist.cpp",
      root / "src/mapping.cpp",
      root / "src/mapping_metadata.cpp",
      root / "src/packet_metadata.cpp",
      root / "src/wire.hpp"};
  const std::vector<std::string> forbidden{std::string("reinterpret") + "_cast",
                                           std::string("__attribute__") +
                                               "((packed))",
                                           "#pragma pack",
                                           "find_package(rclcpp",
                                           "<rclcpp",
                                           "serial_interfaces",
                                           "serial_driver",
                                           "boost/asio",
                                           "/dev/tty",
                                           "reconnect",
                                           "-Wno-",
                                           "NOLINT",
                                           "#pragma GCC diagnostic"};

  // When: the package source contract is scanned without relying on the working
  // directory.
  std::size_t violations = 0U;
  for (const auto &file : files) {
    const auto text = contents(file);
    for (const auto &token : forbidden) {
      if (text.find(token) != std::string::npos) {
        ++violations;
      }
    }
  }

  // Then: the offline library contains no packed trust boundary, I/O, ROS,
  // serial, or suppression.
  EXPECT_EQ(violations, 0U);
}

} // namespace
