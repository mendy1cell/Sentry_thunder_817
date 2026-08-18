// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef SENTRY_HARDWARE_BRIDGE__RUNTIME_CONFIG_HPP_
#define SENTRY_HARDWARE_BRIDGE__RUNTIME_CONFIG_HPP_

#include <chrono>
#include <cstdint>
#include <string>
#include <variant>

#include "sentry_hardware_bridge/encoder.hpp"

namespace sentry_hardware_bridge {

enum class BridgeMode : std::uint8_t { bench_loopback, hardware_smoke };

struct DeviceIdentity {
  const std::string vid;
  const std::string pid;
  const std::string serial_number;
};

struct RuntimeConfig {
  const BridgeMode mode;
  const std::string device_path;
  const std::chrono::milliseconds watchdog_timeout;
  const CommandLimits command_limits;
  const std::string schema_version;
  const DeviceIdentity identity;
};

struct BenchOptions {
  const std::string device_path;
  const double watchdog_timeout_seconds;
  const double linear_limit;
  const double angular_limit;
};

enum class ConfigErrorCode : std::uint8_t {
  unsupported_mode,
  missing_field,
  invalid_field,
  profile_not_configured,
  unsupported_schema,
  unsupported_profile_version,
  unsafe_device_path,
  unsafe_limits
};

struct ConfigError {
  const ConfigErrorCode code;
  const std::string field;
};

using RuntimeConfigResult = std::variant<RuntimeConfig, ConfigError>;

RuntimeConfigResult make_bench_config(const BenchOptions &options);
RuntimeConfigResult load_hardware_config(const std::string &profile_path);

} // namespace sentry_hardware_bridge

#endif
