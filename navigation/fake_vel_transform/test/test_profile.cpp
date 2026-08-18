// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <array>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>
#include <unistd.h>
#include <variant>

#include <gtest/gtest.h>

#include "fake_vel_transform/profile_config.hpp"

namespace {
using fake_vel_transform::ProfileError;
using fake_vel_transform::ProfileErrorCode;

struct TemporaryProfile {
  std::filesystem::path path;

  explicit TemporaryProfile(const std::string &contents) {
    std::array<char, 64> name{"/tmp/fake-vel-profile-XXXXXX.yaml"};
    const int descriptor = ::mkstemps(name.data(), 5);
    if (descriptor >= 0) {
      ::close(descriptor);
      path = name.data();
      std::ofstream output(path);
      output << contents;
    }
  }
  ~TemporaryProfile() {
    if (!path.empty()) {
      std::filesystem::remove(path);
    }
  }
};

std::string complete_profile() {
  return R"(schema_version: 1
profile_version: "1.1.0"
configured: true
frames:
  map: "map"
  base: "base_link"
chassis:
  watchdog_timeout: {value: 0.2}
  max_linear_speed: {value: 1.5}
  max_angular_speed: {value: 2.0}
)";
}

std::string replace_once(std::string source, const std::string &before,
                         const std::string &after) {
  const auto position = source.find(before);
  if (position != std::string::npos) {
    source.replace(position, before.size(), after);
  }
  return source;
}

TEST(ProfileConfig, AcceptsCompleteSyntheticAndBenchProfilesRepeatedly) {
  // Given: complete strict hardware YAML and explicit safe bench parameters.
  TemporaryProfile profile(complete_profile());

  // When: both boundaries are parsed repeatedly.
  const auto first = fake_vel_transform::load_hardware_config(
      profile.path.string(), 0.1, true);
  const auto second = fake_vel_transform::load_hardware_config(
      profile.path.string(), 0.1, true);
  const auto bench = fake_vel_transform::make_bench_config(
      {"map", "base_link", 1.0, 2.0, 0.1, 0.2, 0.0, true});

  // Then: values are exact and traversal has no mutation side effect.
  ASSERT_TRUE(std::holds_alternative<fake_vel_transform::RuntimeConfig>(first));
  ASSERT_TRUE(
      std::holds_alternative<fake_vel_transform::RuntimeConfig>(second));
  ASSERT_TRUE(std::holds_alternative<fake_vel_transform::RuntimeConfig>(bench));
  const auto &config = std::get<fake_vel_transform::RuntimeConfig>(first);
  EXPECT_EQ(config.mode, fake_vel_transform::RuntimeMode::hardware_smoke);
  EXPECT_EQ(config.transform.map_frame, "map");
  EXPECT_EQ(config.transform.base_frame, "base_link");
  EXPECT_EQ(config.transform.command_timeout, std::chrono::milliseconds(200));
  EXPECT_DOUBLE_EQ(config.transform.max_linear, 1.5);
  EXPECT_DOUBLE_EQ(config.transform.max_angular, 2.0);
}

TEST(ProfileConfig, RejectsCurrentUnconfiguredProfileBeforeRuntimeSideEffects) {
  // Given: the checked-in Task 3 profile remains configured:false.
  // When: hardware configuration is loaded.
  const auto result = fake_vel_transform::load_hardware_config(
      FAKE_VEL_CURRENT_PROFILE_PATH, 0.0, true);

  // Then: the explicit blocker is returned before publisher construction.
  ASSERT_TRUE(std::holds_alternative<ProfileError>(result));
  EXPECT_EQ(std::get<ProfileError>(result).code,
            ProfileErrorCode::profile_not_configured);
  EXPECT_EQ(std::get<ProfileError>(result).field, "configured");
}

TEST(ProfileConfig, RejectsStrictTypesFramesTimeoutsAndLimits) {
  // Given: coercing, malformed, and unsafe profile mutations.
  struct Mutation {
    const std::string before;
    const std::string after;
    const std::string field;
    const ProfileErrorCode code;
  };
  const std::array<Mutation, 25> mutations{{
      {"schema_version: 1", "schema_version: \"1\"", "schema_version",
       ProfileErrorCode::invalid_field},
      {"schema_version: 1", "schema_version: 01", "schema_version",
       ProfileErrorCode::invalid_field},
      {"schema_version: 1", "schema_version: +1", "schema_version",
       ProfileErrorCode::invalid_field},
      {"schema_version: 1", "schema_version: 2", "schema_version",
       ProfileErrorCode::unsupported_schema},
      {"profile_version: \"1.1.0\"", "profile_version: 1.1", "profile_version",
       ProfileErrorCode::invalid_field},
      {"configured: true", "configured: \"true\"", "configured",
       ProfileErrorCode::invalid_field},
      {"map: \"map\"", "map: map", "frames.map",
       ProfileErrorCode::invalid_field},
      {"base: \"base_link\"", "base: \"/base_link\"", "frames",
       ProfileErrorCode::invalid_field},
      {"map: \"map\"", "map: \"map//bad\"", "frames",
       ProfileErrorCode::invalid_field},
      {"watchdog_timeout: {value: 0.2}", "watchdog_timeout: {value: \"0.2\"}",
       "chassis.watchdog_timeout.value", ProfileErrorCode::invalid_field},
      {"watchdog_timeout: {value: 0.2}", "watchdog_timeout: {value: +0.2}",
       "chassis.watchdog_timeout.value", ProfileErrorCode::invalid_field},
      {"watchdog_timeout: {value: 0.2}", "watchdog_timeout: {value: 00.2}",
       "chassis.watchdog_timeout.value", ProfileErrorCode::invalid_field},
      {"watchdog_timeout: {value: 0.2}", "watchdog_timeout: {value: 0.2e0}",
       "chassis.watchdog_timeout.value", ProfileErrorCode::invalid_field},
      {"watchdog_timeout: {value: 0.2}", "watchdog_timeout: {value: 0x1}",
       "chassis.watchdog_timeout.value", ProfileErrorCode::invalid_field},
      {"watchdog_timeout: {value: 0.2}", "watchdog_timeout: {value: 0.0009}",
       "chassis.watchdog_timeout.value", ProfileErrorCode::unsafe_limits},
      {"watchdog_timeout: {value: 0.2}",
       "watchdog_timeout: {value: 9999999999999999.0}",
       "chassis.watchdog_timeout.value", ProfileErrorCode::unsafe_limits},
      {"watchdog_timeout: {value: 0.2}", "watchdog_timeout: {value: null}",
       "chassis.watchdog_timeout.value", ProfileErrorCode::invalid_field},
      {"max_linear_speed: {value: 1.5}", "max_linear_speed: {value: 2.5}",
       "chassis.max_linear_speed.value", ProfileErrorCode::unsafe_limits},
      {"max_linear_speed: {value: 1.5}", "max_linear_speed: {value: +1.5}",
       "chassis.max_linear_speed.value", ProfileErrorCode::invalid_field},
      {"max_linear_speed: {value: 1.5}", "max_linear_speed: {value: 01.5}",
       "chassis.max_linear_speed.value", ProfileErrorCode::invalid_field},
      {"max_linear_speed: {value: 1.5}", "max_linear_speed: {value: .nan}",
       "chassis.max_linear_speed.value", ProfileErrorCode::invalid_field},
      {"max_angular_speed: {value: 2.0}", "max_angular_speed: {value: 2.9}",
       "chassis.max_angular_speed.value", ProfileErrorCode::unsafe_limits},
      {"max_angular_speed: {value: 2.0}", "max_angular_speed: {value: 1e2}",
       "chassis.max_angular_speed.value", ProfileErrorCode::invalid_field},
      {"max_angular_speed: {value: 2.0}", "max_angular_speed: {value: .inf}",
       "chassis.max_angular_speed.value", ProfileErrorCode::invalid_field},
      {"max_angular_speed: {value: 2.0}", "max_angular_speed: {value: [2.0]}",
       "chassis.max_angular_speed.value", ProfileErrorCode::invalid_field},
  }};

  // When/Then: every mutation is rejected through a typed result.
  for (const auto &mutation : mutations) {
    TemporaryProfile profile(
        replace_once(complete_profile(), mutation.before, mutation.after));
    const auto result = fake_vel_transform::load_hardware_config(
        profile.path.string(), 0.0, true);
    ASSERT_TRUE(std::holds_alternative<ProfileError>(result)) << mutation.after;
    EXPECT_EQ(std::get<ProfileError>(result).field, mutation.field)
        << mutation.after;
    EXPECT_EQ(std::get<ProfileError>(result).code, mutation.code)
        << mutation.after;
  }
  for (const auto mode : {"", "disabled", "unknown"}) {
    static_cast<void>(mode);
    const auto bench = fake_vel_transform::make_bench_config(
        {"map", "base_link", 2.5, 2.0, 0.1, 0.1, 0.0, true});
    EXPECT_TRUE(std::holds_alternative<ProfileError>(bench));
  }
}

TEST(ProfileConfig, BoundsHardwareWatchdogTimeoutAtBridgeParityMaximum) {
  // Given: complete profiles with the watchdog at and beyond the 1.0 s cap.
  const std::array<std::string, 2> beyond{{"1.5", "60.0"}};
  TemporaryProfile at_bound(replace_once(
      complete_profile(), "watchdog_timeout: {value: 0.2}",
      "watchdog_timeout: {value: 1.0}"));

  // When: each profile is loaded.
  const auto at_bound_result = fake_vel_transform::load_hardware_config(
      at_bound.path.string(), 0.0, true);

  // Then: the 1.0 s boundary feeds exactly 1000 ms command/reference
  // timeouts, and anything beyond it is rejected as unsafe.
  ASSERT_TRUE(std::holds_alternative<fake_vel_transform::RuntimeConfig>(
      at_bound_result));
  const auto &config =
      std::get<fake_vel_transform::RuntimeConfig>(at_bound_result);
  EXPECT_EQ(config.transform.command_timeout, std::chrono::milliseconds(1000));
  EXPECT_EQ(config.transform.reference_timeout,
            std::chrono::milliseconds(1000));

  for (const auto &watchdog : beyond) {
    SCOPED_TRACE(watchdog);
    TemporaryProfile profile(replace_once(
        complete_profile(), "watchdog_timeout: {value: 0.2}",
        "watchdog_timeout: {value: " + watchdog + "}"));
    const auto result = fake_vel_transform::load_hardware_config(
        profile.path.string(), 0.0, true);
    ASSERT_TRUE(std::holds_alternative<ProfileError>(result))
        << "watchdog " << watchdog << " must be rejected";
    EXPECT_EQ(std::get<ProfileError>(result).field,
              "chassis.watchdog_timeout.value");
    EXPECT_EQ(std::get<ProfileError>(result).code,
              ProfileErrorCode::unsafe_limits);
  }
}

} // namespace
