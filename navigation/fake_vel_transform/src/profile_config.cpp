// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include "fake_vel_transform/profile_config.hpp"

#include <cmath>
#include <optional>
#include <string>
#include <utility>

#include <yaml-cpp/yaml.h>

#include "profile_numeric.hpp"
#include "profile_yaml.hpp"

namespace fake_vel_transform {
namespace {

constexpr double kMaximumLinear = 2.4;
constexpr double kMaximumAngular = 8.0;  // was 2.8; matches the bridge hard limit
constexpr double kMinimumBenchTimeout = 0.02;
constexpr double kMaximumBenchTimeout = 1.0;
constexpr double kMaximumHardwareWatchdog = 1.0;

RuntimeConfigResult error(const ProfileErrorCode code, std::string field) {
  return ProfileError{code, std::move(field)};
}

template <typename Value>
std::optional<ProfileError>
scalar_error(const detail::StrictScalarResult<Value> &result) {
  if (std::holds_alternative<ProfileError>(result)) {
    return std::get<ProfileError>(result);
  }
  return std::nullopt;
}

RuntimeConfigResult checked_config(const RuntimeMode mode,
                                   const TransformConfig &config) {
  const auto result = make_transform_config(config);
  if (std::holds_alternative<TransformConfigError>(result)) {
    switch (std::get<TransformConfigError>(result)) {
    case TransformConfigError::invalid_frame:
      return error(ProfileErrorCode::invalid_field, "frames");
    case TransformConfigError::invalid_limit:
      return error(ProfileErrorCode::unsafe_limits, "chassis");
    case TransformConfigError::invalid_timeout:
      return error(ProfileErrorCode::unsafe_limits, "timeouts");
    case TransformConfigError::invalid_spin:
      return error(ProfileErrorCode::unsafe_limits, "static_spin");
    }
  }
  return RuntimeConfig{mode, std::get<TransformConfig>(result)};
}

} // namespace

RuntimeConfigResult make_bench_config(const BenchOptions &options) {
  const bool safe_timeout =
      std::isfinite(options.command_timeout_seconds) &&
      std::isfinite(options.reference_timeout_seconds) &&
      options.command_timeout_seconds >= kMinimumBenchTimeout &&
      options.reference_timeout_seconds >= kMinimumBenchTimeout &&
      options.command_timeout_seconds <= kMaximumBenchTimeout &&
      options.reference_timeout_seconds <= kMaximumBenchTimeout;
  const auto command =
      detail::checked_milliseconds(options.command_timeout_seconds);
  const auto reference =
      detail::checked_milliseconds(options.reference_timeout_seconds);
  if (!safe_timeout || !command || !reference) {
    return error(ProfileErrorCode::unsafe_limits, "bench_timeouts");
  }
  return checked_config(RuntimeMode::bench_loopback,
                        {options.map_frame, options.base_frame,
                         options.max_linear, options.max_angular, *command,
                         *reference, options.static_spin,
                         options.forward_input_angular_z, ""});
}

RuntimeConfigResult load_hardware_config(const std::string &profile_path,
                                         const double static_spin,
                                         const bool forward_input_angular_z) {
  try {
    const YAML::Node root = YAML::LoadFile(profile_path);
    const auto schema =
        detail::strict_integer(root, {"schema_version"}, "schema_version");
    if (const auto scalar = scalar_error(schema)) {
      return *scalar;
    }
    if (std::get<int>(schema) != 1) {
      return error(ProfileErrorCode::unsupported_schema, "schema_version");
    }
    const auto version =
        detail::strict_string(root, {"profile_version"}, "profile_version");
    if (const auto scalar = scalar_error(version)) {
      return *scalar;
    }
    if (std::get<std::string>(version) != "1.1.0") {
      return error(ProfileErrorCode::unsupported_profile_version,
                   "profile_version");
    }
    const auto configured =
        detail::strict_bool(root, {"configured"}, "configured");
    if (const auto scalar = scalar_error(configured)) {
      return *scalar;
    }
    if (!std::get<bool>(configured)) {
      return error(ProfileErrorCode::profile_not_configured, "configured");
    }
    const auto map =
        detail::strict_string(root, {"frames", "map"}, "frames.map");
    if (const auto scalar = scalar_error(map)) {
      return *scalar;
    }
    const auto base =
        detail::strict_string(root, {"frames", "base"}, "frames.base");
    if (const auto scalar = scalar_error(base)) {
      return *scalar;
    }
    const auto watchdog = detail::strict_finite_double(
        root, {"chassis", "watchdog_timeout", "value"},
        "chassis.watchdog_timeout.value");
    if (const auto scalar = scalar_error(watchdog)) {
      return *scalar;
    }
    const auto linear = detail::strict_finite_double(
        root, {"chassis", "max_linear_speed", "value"},
        "chassis.max_linear_speed.value");
    if (const auto scalar = scalar_error(linear)) {
      return *scalar;
    }
    const auto angular = detail::strict_finite_double(
        root, {"chassis", "max_angular_speed", "value"},
        "chassis.max_angular_speed.value");
    if (const auto scalar = scalar_error(angular)) {
      return *scalar;
    }
    const auto timeout =
        detail::checked_milliseconds(std::get<double>(watchdog));
    if (!timeout) {
      return error(ProfileErrorCode::unsafe_limits,
                   "chassis.watchdog_timeout.value");
    }
    if (std::get<double>(watchdog) > kMaximumHardwareWatchdog) {
      return error(ProfileErrorCode::unsafe_limits,
                   "chassis.watchdog_timeout.value");
    }
    if (std::get<double>(linear) <= 0.0 ||
        std::get<double>(linear) > kMaximumLinear) {
      return error(ProfileErrorCode::unsafe_limits,
                   "chassis.max_linear_speed.value");
    }
    if (std::get<double>(angular) <= 0.0 ||
        std::get<double>(angular) > kMaximumAngular) {
      return error(ProfileErrorCode::unsafe_limits,
                   "chassis.max_angular_speed.value");
    }
    return checked_config(
        RuntimeMode::hardware_smoke,
        {std::get<std::string>(map), std::get<std::string>(base),
         std::get<double>(linear), std::get<double>(angular), *timeout,
         *timeout, static_spin, forward_input_angular_z, ""});
  } catch (const YAML::Exception &) {
    return error(ProfileErrorCode::invalid_field, "profile");
  }
}

} // namespace fake_vel_transform
