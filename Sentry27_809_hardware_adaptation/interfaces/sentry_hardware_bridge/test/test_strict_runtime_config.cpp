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

#include "sentry_hardware_bridge/packets.hpp"
#include "sentry_hardware_bridge/runtime_config.hpp"

namespace sentry_hardware_bridge::test_support {
void expect_strict_numeric_profile_boundaries();
}

namespace {
using sentry_hardware_bridge::ConfigError;
using sentry_hardware_bridge::ConfigErrorCode;

namespace test_support = sentry_hardware_bridge::test_support;

struct TemporaryProfile {
  std::filesystem::path path;

  explicit TemporaryProfile(const std::string &contents) {
    std::array<char, 64> name{"/tmp/sentry-profile-XXXXXX.yaml"};
    const int descriptor = ::mkstemps(name.data(), 5);
    if (descriptor < 0) {
      return;
    }
    ::close(descriptor);
    path = name.data();
    std::ofstream output(path);
    output << contents;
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
firmware:
  protocol_version: {value: "packet-schema-e53e9c4911a03324"}
serial:
  stable_symlink: {value: "/dev/serial/by-id/usb-Synthetic_MCU_TEST001-if00"}
  vid: {value: "0483"}
  pid: {value: "5740"}
  serial_number: {value: "TEST001"}
  baud_rate: {value: 115200}
  data_bits: {value: 8}
  parity: {value: "none"}
  stop_bits: {value: 1}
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

struct HostileProfileCase {
  const std::string text;
  const std::string field;
  const ConfigErrorCode code;
};

struct ExpectedConfigError {
  const std::string field;
  const ConfigErrorCode code;
};

HostileProfileCase hostile(const std::string &before, const std::string &after,
                           ExpectedConfigError expected) {
  return {replace_once(complete_profile(), before, after),
          std::move(expected.field), expected.code};
}

TEST(RuntimeConfig, AcceptsOnlyStrictHardwareProfileScalarTypes) {
  // yaml-cpp 0.8 reports plain scalars with tag ?, quoted scalars with tag !,
  // explicit !!str with its canonical tag, and Style()==Default for all three.
  // Given: a complete profile and coercing/null/container mutations per field.
  TemporaryProfile complete(complete_profile());
  TemporaryProfile single_quoted(replace_once(complete_profile(),
                                              "profile_version: \"1.1.0\"",
                                              "profile_version: '1.1.0'"));
  TemporaryProfile explicit_string(
      replace_once(complete_profile(), "profile_version: \"1.1.0\"",
                   "profile_version: !!str 1.1.0"));
  TemporaryProfile integer_numeric(
      replace_once(complete_profile(), "watchdog_timeout: {value: 0.2}",
                   "watchdog_timeout: {value: 1}"));
  const std::array<HostileProfileCase, 34> hostile_profiles{{
      {"- schema_version\n", "schema_version", ConfigErrorCode::invalid_field},
      hostile("schema_version: 1", "schema_version: \"1\"",
              {"schema_version", ConfigErrorCode::invalid_field}),
      hostile("schema_version: 1", "schema_version: '1'",
              {"schema_version", ConfigErrorCode::invalid_field}),
      hostile("schema_version: 1", "schema_version: 1.0",
              {"schema_version", ConfigErrorCode::invalid_field}),
      hostile("schema_version: 1", "schema_version: true",
              {"schema_version", ConfigErrorCode::invalid_field}),
      hostile("schema_version: 1", "schema_version: null",
              {"schema_version", ConfigErrorCode::invalid_field}),
      hostile("schema_version: 1", "schema_version: [1]",
              {"schema_version", ConfigErrorCode::invalid_field}),
      hostile("schema_version: 1", "schema_version: {value: 1}",
              {"schema_version", ConfigErrorCode::invalid_field}),
      hostile("schema_version: 1", "schema_version: 2",
              {"schema_version", ConfigErrorCode::unsupported_schema}),
      hostile("schema_version: 1\n", "",
              {"schema_version", ConfigErrorCode::missing_field}),
      hostile("profile_version: \"1.1.0\"", "profile_version: 1.1",
              {"profile_version", ConfigErrorCode::invalid_field}),
      hostile("profile_version: \"1.1.0\"", "profile_version: true",
              {"profile_version", ConfigErrorCode::invalid_field}),
      hostile("profile_version: \"1.1.0\"", "profile_version: null",
              {"profile_version", ConfigErrorCode::invalid_field}),
      hostile("profile_version: \"1.1.0\"", "profile_version: [1, 1, 0]",
              {"profile_version", ConfigErrorCode::invalid_field}),
      hostile("profile_version: \"1.1.0\"", "profile_version: {value: x}",
              {"profile_version", ConfigErrorCode::invalid_field}),
      hostile(
          "profile_version: \"1.1.0\"", "profile_version: \"1.0.0\"",
          {"profile_version", ConfigErrorCode::unsupported_profile_version}),
      hostile("profile_version: \"1.1.0\"\n", "",
              {"profile_version", ConfigErrorCode::missing_field}),
      hostile("configured: true", "configured: \"true\"",
              {"configured", ConfigErrorCode::invalid_field}),
      hostile("configured: true", "configured: null",
              {"configured", ConfigErrorCode::invalid_field}),
      hostile("configured: true", "configured: [true]",
              {"configured", ConfigErrorCode::invalid_field}),
      hostile(
          "value: \"packet-schema-e53e9c4911a03324\"", "value: 27",
          {"firmware.protocol_version.value", ConfigErrorCode::invalid_field}),
      hostile("value: \"/dev/serial/by-id/usb-Synthetic_MCU_TEST001-if00\"",
              "value: 27",
              {"serial.stable_symlink.value", ConfigErrorCode::invalid_field}),
      hostile("serial:\n  stable_symlink:",
              "serial: []\nserial_unused:\n  stable_symlink:",
              {"serial.stable_symlink.value", ConfigErrorCode::invalid_field}),
      hostile("vid: {value: \"0483\"}", "vid: {value: 483}",
              {"serial.vid.value", ConfigErrorCode::invalid_field}),
      hostile("pid: {value: \"5740\"}", "pid: {value: 5740}",
              {"serial.pid.value", ConfigErrorCode::invalid_field}),
      hostile("serial_number: {value: \"TEST001\"}",
              "serial_number: {value: 1001}",
              {"serial.serial_number.value", ConfigErrorCode::invalid_field}),
      hostile("baud_rate: {value: 115200}", "baud_rate: {value: \"115200\"}",
              {"serial.baud_rate.value", ConfigErrorCode::invalid_field}),
      hostile("data_bits: {value: 8}", "data_bits: {value: [8]}",
              {"serial.data_bits.value", ConfigErrorCode::invalid_field}),
      hostile("stop_bits: {value: 1}", "stop_bits: {value: null}",
              {"serial.stop_bits.value", ConfigErrorCode::invalid_field}),
      hostile(
          "watchdog_timeout: {value: 0.2}",
          "watchdog_timeout: {value: \"0.2\"}",
          {"chassis.watchdog_timeout.value", ConfigErrorCode::invalid_field}),
      hostile(
          "max_linear_speed: {value: 1.5}",
          "max_linear_speed: {value: \"1.5\"}",
          {"chassis.max_linear_speed.value", ConfigErrorCode::invalid_field}),
      hostile(
          "max_linear_speed: {value: 1.5}", "max_linear_speed: {value: .nan}",
          {"chassis.max_linear_speed.value", ConfigErrorCode::invalid_field}),
      hostile(
          "max_angular_speed: {value: 2.0}", "max_angular_speed: {value: .inf}",
          {"chassis.max_angular_speed.value", ConfigErrorCode::invalid_field}),
      hostile(
          "watchdog_timeout: {value: 0.2}",
          "watchdog_timeout: {value: {seconds: 0.2}}",
          {"chassis.watchdog_timeout.value", ConfigErrorCode::invalid_field}),
  }};

  // When: valid traversal repeats and every hostile profile is parsed.
  const auto first =
      sentry_hardware_bridge::load_hardware_config(complete.path.string());
  const auto second =
      sentry_hardware_bridge::load_hardware_config(complete.path.string());
  const auto single_quoted_result =
      sentry_hardware_bridge::load_hardware_config(single_quoted.path.string());
  const auto explicit_string_result =
      sentry_hardware_bridge::load_hardware_config(
          explicit_string.path.string());
  const auto integer_numeric_result =
      sentry_hardware_bridge::load_hardware_config(
          integer_numeric.path.string());

  // Then: exact values parse and no scalar/container coercion is accepted.
  ASSERT_TRUE(
      std::holds_alternative<sentry_hardware_bridge::RuntimeConfig>(first));
  ASSERT_TRUE(
      std::holds_alternative<sentry_hardware_bridge::RuntimeConfig>(second));
  ASSERT_TRUE(std::holds_alternative<sentry_hardware_bridge::RuntimeConfig>(
      single_quoted_result));
  ASSERT_TRUE(std::holds_alternative<sentry_hardware_bridge::RuntimeConfig>(
      explicit_string_result));
  ASSERT_TRUE(std::holds_alternative<sentry_hardware_bridge::RuntimeConfig>(
      integer_numeric_result));
  const auto &config = std::get<sentry_hardware_bridge::RuntimeConfig>(first);
  EXPECT_EQ(config.mode, sentry_hardware_bridge::BridgeMode::hardware_smoke);
  EXPECT_EQ(config.device_path,
            "/dev/serial/by-id/usb-Synthetic_MCU_TEST001-if00");
  EXPECT_EQ(config.watchdog_timeout, std::chrono::milliseconds(200));
  EXPECT_FLOAT_EQ(config.command_limits.linear_x.minimum, -1.5F);
  EXPECT_FLOAT_EQ(config.command_limits.linear_x.maximum, 1.5F);
  EXPECT_FLOAT_EQ(config.command_limits.angular_z.minimum, -2.0F);
  EXPECT_FLOAT_EQ(config.command_limits.angular_z.maximum, 2.0F);
  EXPECT_EQ(config.schema_version,
            sentry_hardware_bridge::kSupportedSchemaVersion);
  EXPECT_EQ(config.identity.vid, "0483");
  EXPECT_EQ(config.identity.pid, "5740");
  EXPECT_EQ(config.identity.serial_number, "TEST001");
  for (const auto &hostile_profile : hostile_profiles) {
    SCOPED_TRACE(hostile_profile.field + "\n" + hostile_profile.text);
    TemporaryProfile profile(hostile_profile.text);
    const auto result =
        sentry_hardware_bridge::load_hardware_config(profile.path.string());
    ASSERT_TRUE(std::holds_alternative<ConfigError>(result));
    EXPECT_EQ(std::get<ConfigError>(result).field, hostile_profile.field);
    EXPECT_EQ(std::get<ConfigError>(result).code, hostile_profile.code);
  }
  test_support::expect_strict_numeric_profile_boundaries();
}

TEST(RuntimeConfig, BoundsHardwareWatchdogTimeoutAtBenchParityMaximum) {
  // Given: complete profiles with the watchdog at and beyond the 1.0 s cap.
  const std::array<std::string, 4> beyond{{"1.0001", "2.0", "60.0",
                                           "1000000000.0"}};
  TemporaryProfile at_bound(replace_once(
      complete_profile(), "watchdog_timeout: {value: 0.2}",
      "watchdog_timeout: {value: 1.0}"));

  // When: each profile is loaded.
  const auto at_bound_result =
      sentry_hardware_bridge::load_hardware_config(at_bound.path.string());

  // Then: the 1.0 s boundary itself parses to exactly 1000 ms.
  ASSERT_TRUE(
      std::holds_alternative<sentry_hardware_bridge::RuntimeConfig>(
          at_bound_result));
  EXPECT_EQ(
      std::get<sentry_hardware_bridge::RuntimeConfig>(at_bound_result)
          .watchdog_timeout,
      std::chrono::milliseconds(1000));

  for (const auto &watchdog : beyond) {
    SCOPED_TRACE(watchdog);
    TemporaryProfile profile(replace_once(
        complete_profile(), "watchdog_timeout: {value: 0.2}",
        "watchdog_timeout: {value: " + watchdog + "}"));
    const auto result =
        sentry_hardware_bridge::load_hardware_config(profile.path.string());
    ASSERT_TRUE(std::holds_alternative<ConfigError>(result))
        << "watchdog " << watchdog << " must be rejected";
    EXPECT_EQ(std::get<ConfigError>(result).field,
              "chassis.watchdog_timeout.value");
    EXPECT_EQ(std::get<ConfigError>(result).code,
              ConfigErrorCode::unsafe_limits);
  }
}

} // namespace
