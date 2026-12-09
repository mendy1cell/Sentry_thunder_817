// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
// Modified 2026 Thunder Team

#include "sentry_hardware_bridge/runtime_config.hpp"

#include <cmath>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>

#include <yaml-cpp/yaml.h>

#include "runtime_config_numeric.hpp"
#include "runtime_config_yaml.hpp"
#include "sentry_hardware_bridge/packets.hpp"

namespace sentry_hardware_bridge {
namespace {

constexpr double kBenchMaximumWatchdogSeconds = 1.0;
constexpr double kBenchMaximumLinear = 0.5;
constexpr double kBenchMaximumAngular = 1.0;
constexpr double kHardwareMaximumLinear = 2.4;
constexpr double kHardwareMaximumAngular = 8.0;  // was 2.8; MCU CHASSIS_HOST_WZ_MAX is 12
constexpr double kHardwareMaximumWatchdogSeconds = 1.0;
constexpr std::string_view kProfilePacketSchema =
    "packet-schema-thunder-v2";

template <typename Value>
std::optional<ConfigError>
scalar_error(const detail::StrictScalarResult<Value> &result) {
  if (std::holds_alternative<ConfigError>(result)) {
    return std::get<ConfigError>(result);
  }
  return std::nullopt;
}

CommandLimits symmetric_limits(const float linear_max,
                               const float angular_max) {
  const auto linear_min = -linear_max;
  const auto angular_min = -angular_max;
  return {{linear_min, linear_max},   {linear_min, linear_max},
          {linear_min, linear_max},   {angular_min, angular_max},
          {angular_min, angular_max}, {angular_min, angular_max}};
}

RuntimeConfigResult config_error(const ConfigErrorCode code,
                                 std::string field) {
  return ConfigError{code, std::move(field)};
}

bool finite_positive(const double value) {
  return std::isfinite(value) && value > 0.0;
}

} // namespace

RuntimeConfigResult make_bench_config(const BenchOptions &options) {
  const std::filesystem::path path(options.device_path);
  if (!path.is_absolute() || path.lexically_normal() != path ||
      options.device_path.rfind("/dev/pts/", 0U) != 0U) {
    return config_error(ConfigErrorCode::unsafe_device_path, "device_path");
  }
  if (!finite_positive(options.watchdog_timeout_seconds) ||
      !finite_positive(options.linear_limit) ||
      !finite_positive(options.angular_limit) ||
      options.watchdog_timeout_seconds > kBenchMaximumWatchdogSeconds ||
      options.linear_limit > kBenchMaximumLinear ||
      options.angular_limit > kBenchMaximumAngular) {
    return config_error(ConfigErrorCode::unsafe_limits, "bench_limits");
  }
  const auto timeout =
      detail::checked_milliseconds(options.watchdog_timeout_seconds);
  const auto linear = detail::conservative_float(options.linear_limit);
  const auto angular = detail::conservative_float(options.angular_limit);
  if (!timeout || !linear || !angular) {
    return config_error(ConfigErrorCode::unsafe_limits, "watchdog_timeout");
  }
  return RuntimeConfig{BridgeMode::bench_loopback,
                       options.device_path,
                       *timeout,
                       symmetric_limits(*linear, *angular),
                       std::string(kSupportedSchemaVersion),
                       DeviceIdentity{"", "", ""}};
}

RuntimeConfigResult load_hardware_config(const std::string &profile_path) {
  try {
    const YAML::Node root = YAML::LoadFile(profile_path);
    const auto schema_version =
        detail::strict_integer(root, {"schema_version"}, "schema_version");
    if (const auto error = scalar_error(schema_version)) {
      return *error;
    }
    if (std::get<int>(schema_version) != 1) {
      return config_error(ConfigErrorCode::unsupported_schema,
                          "schema_version");
    }
    const auto profile_version =
        detail::strict_string(root, {"profile_version"}, "profile_version");
    if (const auto error = scalar_error(profile_version)) {
      return *error;
    }
    if (std::get<std::string>(profile_version) != "1.1.0") {
      return config_error(ConfigErrorCode::unsupported_profile_version,
                          "profile_version");
    }
    const auto configured =
        detail::strict_bool(root, {"configured"}, "configured");
    if (const auto error = scalar_error(configured)) {
      return *error;
    }
    if (!std::get<bool>(configured)) {
      return config_error(ConfigErrorCode::profile_not_configured,
                          "configured");
    }
    const auto schema =
        detail::strict_string(root, {"firmware", "protocol_version", "value"},
                              "firmware.protocol_version.value");
    if (const auto error = scalar_error(schema)) {
      return *error;
    }
    if (std::get<std::string>(schema) != kProfilePacketSchema) {
      return config_error(ConfigErrorCode::unsupported_schema,
                          "firmware.protocol_version.value");
    }
    const auto device =
        detail::strict_string(root, {"serial", "stable_symlink", "value"},
                              "serial.stable_symlink.value");
    if (const auto error = scalar_error(device)) {
      return *error;
    }
    const auto vid = detail::strict_string(root, {"serial", "vid", "value"},
                                           "serial.vid.value");
    if (const auto error = scalar_error(vid)) {
      return *error;
    }
    const auto pid = detail::strict_string(root, {"serial", "pid", "value"},
                                           "serial.pid.value");
    if (const auto error = scalar_error(pid)) {
      return *error;
    }
    const auto serial =
        detail::strict_string(root, {"serial", "serial_number", "value"},
                              "serial.serial_number.value");
    if (const auto error = scalar_error(serial)) {
      return *error;
    }
    const auto baud = detail::strict_integer(
        root, {"serial", "baud_rate", "value"}, "serial.baud_rate.value");
    if (const auto error = scalar_error(baud)) {
      return *error;
    }
    const auto bits = detail::strict_integer(
        root, {"serial", "data_bits", "value"}, "serial.data_bits.value");
    if (const auto error = scalar_error(bits)) {
      return *error;
    }
    const auto parity = detail::strict_string(
        root, {"serial", "parity", "value"}, "serial.parity.value");
    if (const auto error = scalar_error(parity)) {
      return *error;
    }
    const auto stop = detail::strict_integer(
        root, {"serial", "stop_bits", "value"}, "serial.stop_bits.value");
    if (const auto error = scalar_error(stop)) {
      return *error;
    }
    if (std::get<int>(baud) != 115200) {
      return config_error(ConfigErrorCode::invalid_field,
                          "serial.baud_rate.value");
    }
    if (std::get<int>(bits) != 8) {
      return config_error(ConfigErrorCode::invalid_field,
                          "serial.data_bits.value");
    }
    if (std::get<std::string>(parity) != "none") {
      return config_error(ConfigErrorCode::invalid_field,
                          "serial.parity.value");
    }
    if (std::get<int>(stop) != 1) {
      return config_error(ConfigErrorCode::invalid_field,
                          "serial.stop_bits.value");
    }
    const auto watchdog = detail::strict_finite_double(
        root, {"chassis", "watchdog_timeout", "value"},
        "chassis.watchdog_timeout.value");
    if (const auto error = scalar_error(watchdog)) {
      return *error;
    }
    const auto linear = detail::strict_finite_double(
        root, {"chassis", "max_linear_speed", "value"},
        "chassis.max_linear_speed.value");
    if (const auto error = scalar_error(linear)) {
      return *error;
    }
    const auto angular = detail::strict_finite_double(
        root, {"chassis", "max_angular_speed", "value"},
        "chassis.max_angular_speed.value");
    if (const auto error = scalar_error(angular)) {
      return *error;
    }
    const auto linear_limit =
        detail::conservative_float(std::get<double>(linear));
    if (!linear_limit) {
      return config_error(ConfigErrorCode::invalid_field,
                          "chassis.max_linear_speed.value");
    }
    const auto angular_limit =
        detail::conservative_float(std::get<double>(angular));
    if (!angular_limit) {
      return config_error(ConfigErrorCode::invalid_field,
                          "chassis.max_angular_speed.value");
    }
    if (!finite_positive(std::get<double>(watchdog))) {
      return config_error(ConfigErrorCode::unsafe_limits,
                          "chassis.watchdog_timeout.value");
    }
    if (!finite_positive(std::get<double>(linear)) ||
        std::get<double>(linear) > kHardwareMaximumLinear) {
      return config_error(ConfigErrorCode::unsafe_limits,
                          "chassis.max_linear_speed.value");
    }
    if (!finite_positive(std::get<double>(angular)) ||
        std::get<double>(angular) > kHardwareMaximumAngular) {
      return config_error(ConfigErrorCode::unsafe_limits,
                          "chassis.max_angular_speed.value");
    }
    const auto timeout =
        detail::checked_milliseconds(std::get<double>(watchdog));
    if (!timeout) {
      return config_error(ConfigErrorCode::invalid_field,
                          "chassis.watchdog_timeout.value");
    }
    if (std::get<double>(watchdog) > kHardwareMaximumWatchdogSeconds) {
      return config_error(ConfigErrorCode::unsafe_limits,
                          "chassis.watchdog_timeout.value");
    }
    return RuntimeConfig{BridgeMode::hardware_smoke,
                         std::get<std::string>(device),
                         *timeout,
                         symmetric_limits(*linear_limit, *angular_limit),
                         std::string(kSupportedSchemaVersion),
                         DeviceIdentity{std::get<std::string>(vid),
                                        std::get<std::string>(pid),
                                        std::get<std::string>(serial)}};
  } catch (const YAML::Exception &) {
    return config_error(ConfigErrorCode::invalid_field, "profile");
  }
}

} // namespace sentry_hardware_bridge
