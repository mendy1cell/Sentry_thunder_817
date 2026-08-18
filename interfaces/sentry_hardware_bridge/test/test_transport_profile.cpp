// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <string>
#include <variant>

#include <gtest/gtest.h>

#include "sentry_hardware_bridge/runtime_config.hpp"

namespace {
using sentry_hardware_bridge::BenchOptions;
using sentry_hardware_bridge::ConfigError;
using sentry_hardware_bridge::ConfigErrorCode;

TEST(RuntimeConfig, RejectsCurrentIncompleteHardwareProfile) {
  // Given: the incomplete profile and unsafe bench inputs.
  const std::string path = SENTRY_CURRENT_PROFILE_PATH;
  const BenchOptions direct{"/dev/ttyACM0", 0.2, 0.4, 0.8};
  const BenchOptions excessive{"/dev/pts/1", 2.0, 2.4, 2.8};

  // When: hardware and bench configurations are parsed.
  const auto result = sentry_hardware_bridge::load_hardware_config(path);
  const auto direct_result = sentry_hardware_bridge::make_bench_config(direct);
  const auto excessive_result =
      sentry_hardware_bridge::make_bench_config(excessive);

  // Then: each rejection is typed before device access.
  ASSERT_TRUE(std::holds_alternative<ConfigError>(result));
  EXPECT_EQ(std::get<ConfigError>(result).code,
            ConfigErrorCode::profile_not_configured);
  ASSERT_TRUE(std::holds_alternative<ConfigError>(direct_result));
  EXPECT_EQ(std::get<ConfigError>(direct_result).code,
            ConfigErrorCode::unsafe_device_path);
  ASSERT_TRUE(std::holds_alternative<ConfigError>(excessive_result));
  EXPECT_EQ(std::get<ConfigError>(excessive_result).code,
            ConfigErrorCode::unsafe_limits);
}

} // namespace
