// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <array>
#include <filesystem>
#include <fstream>
#include <string>
#include <unistd.h>
#include <variant>

#include <gtest/gtest.h>

#include "sentry_hardware_bridge/runtime_config.hpp"

namespace sentry_hardware_bridge::test_support {
namespace {

struct TemporaryProfile {
  std::filesystem::path path;

  explicit TemporaryProfile(const std::string &contents) {
    std::array<char, 64> name{"/tmp/sentry-numeric-XXXXXX.yaml"};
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

struct NumericCase {
  const std::string before;
  const std::string after;
  const std::string field;
  const ConfigErrorCode code;
};

} // namespace

void expect_strict_numeric_profile_boundaries() {
  const std::array<NumericCase, 30> cases{{
      {"schema_version: 1", "schema_version: 01", "schema_version",
       ConfigErrorCode::invalid_field},
      {"schema_version: 1", "schema_version: +1", "schema_version",
       ConfigErrorCode::invalid_field},
      {"schema_version: 1", "schema_version: 0x1", "schema_version",
       ConfigErrorCode::invalid_field},
      {"schema_version: 1", "schema_version: 0o1", "schema_version",
       ConfigErrorCode::invalid_field},
      {"schema_version: 1", "schema_version: 0b1", "schema_version",
       ConfigErrorCode::invalid_field},
      {"schema_version: 1", "schema_version: 1_0", "schema_version",
       ConfigErrorCode::invalid_field},
      {"baud_rate: {value: 115200}", "baud_rate: {value: 0115200}",
       "serial.baud_rate.value", ConfigErrorCode::invalid_field},
      {"baud_rate: {value: 115200}", "baud_rate: {value: 115200junk}",
       "serial.baud_rate.value", ConfigErrorCode::invalid_field},
      {"baud_rate: {value: 115200}", "baud_rate: {value: 999999999999}",
       "serial.baud_rate.value", ConfigErrorCode::invalid_field},
      {"data_bits: {value: 8}", "data_bits: {value: 08}",
       "serial.data_bits.value", ConfigErrorCode::invalid_field},
      {"stop_bits: {value: 1}", "stop_bits: {value: 01}",
       "serial.stop_bits.value", ConfigErrorCode::invalid_field},
      {"watchdog_timeout: {value: 0.2}", "watchdog_timeout: {value: 2e-1}",
       "chassis.watchdog_timeout.value", ConfigErrorCode::invalid_field},
      {"watchdog_timeout: {value: 0.2}", "watchdog_timeout: {value: +0.2}",
       "chassis.watchdog_timeout.value", ConfigErrorCode::invalid_field},
      {"watchdog_timeout: {value: 0.2}", "watchdog_timeout: {value: 00.2}",
       "chassis.watchdog_timeout.value", ConfigErrorCode::invalid_field},
      {"watchdog_timeout: {value: 0.2}", "watchdog_timeout: {value: 0x1.0p0}",
       "chassis.watchdog_timeout.value", ConfigErrorCode::invalid_field},
      {"watchdog_timeout: {value: 0.2}", "watchdog_timeout: {value: 2.}",
       "chassis.watchdog_timeout.value", ConfigErrorCode::invalid_field},
      {"watchdog_timeout: {value: 0.2}", "watchdog_timeout: {value: 0.2junk}",
       "chassis.watchdog_timeout.value", ConfigErrorCode::invalid_field},
      {"watchdog_timeout: {value: 0.2}", "watchdog_timeout: {value: 1e308}",
       "chassis.watchdog_timeout.value", ConfigErrorCode::invalid_field},
      {"watchdog_timeout: {value: 0.2}",
       "watchdog_timeout: {value: 9999999999999999.0}",
       "chassis.watchdog_timeout.value", ConfigErrorCode::invalid_field},
      {"watchdog_timeout: {value: 0.2}", "watchdog_timeout: {value: 0.0009}",
       "chassis.watchdog_timeout.value", ConfigErrorCode::invalid_field},
      {"watchdog_timeout: {value: 0.2}", "watchdog_timeout: {value: -0}",
       "chassis.watchdog_timeout.value", ConfigErrorCode::unsafe_limits},
      {"watchdog_timeout: {value: 0.2}", "watchdog_timeout: {value: 0.0}",
       "chassis.watchdog_timeout.value", ConfigErrorCode::unsafe_limits},
      {"watchdog_timeout: {value: 0.2}", "watchdog_timeout: {value: -0.0}",
       "chassis.watchdog_timeout.value", ConfigErrorCode::unsafe_limits},
      {"max_linear_speed: {value: 1.5}", "max_linear_speed: {value: 15e-1}",
       "chassis.max_linear_speed.value", ConfigErrorCode::invalid_field},
      {"max_linear_speed: {value: 1.5}", "max_linear_speed: {value: +1.5}",
       "chassis.max_linear_speed.value", ConfigErrorCode::invalid_field},
      {"max_linear_speed: {value: 1.5}", "max_linear_speed: {value: 0x1.8p0}",
       "chassis.max_linear_speed.value", ConfigErrorCode::invalid_field},
      {"max_linear_speed: {value: 1.5}",
       "max_linear_speed: {value: 999999999999999999999999999999999999999.0}",
       "chassis.max_linear_speed.value", ConfigErrorCode::invalid_field},
      {"max_linear_speed: {value: 1.5}",
       "max_linear_speed: {value: "
       "0.00000000000000000000000000000000000000000000000001}",
       "chassis.max_linear_speed.value", ConfigErrorCode::invalid_field},
      {"max_linear_speed: {value: 1.5}", "max_linear_speed: {value: -1.5}",
       "chassis.max_linear_speed.value", ConfigErrorCode::unsafe_limits},
      {"max_angular_speed: {value: 2.0}", "max_angular_speed: {value: 02.0}",
       "chassis.max_angular_speed.value", ConfigErrorCode::invalid_field},
  }};

  for (const auto &profile_case : cases) {
    SCOPED_TRACE(profile_case.field + " value=" + profile_case.after);
    TemporaryProfile profile(replace_once(
        complete_profile(), profile_case.before, profile_case.after));
    const auto result = load_hardware_config(profile.path.string());
    ASSERT_TRUE(std::holds_alternative<ConfigError>(result));
    EXPECT_EQ(std::get<ConfigError>(result).field, profile_case.field);
    EXPECT_EQ(std::get<ConfigError>(result).code, profile_case.code);
  }
}

} // namespace sentry_hardware_bridge::test_support
