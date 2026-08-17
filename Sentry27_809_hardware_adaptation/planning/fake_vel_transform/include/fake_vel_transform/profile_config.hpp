// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef FAKE_VEL_TRANSFORM__PROFILE_CONFIG_HPP_
#define FAKE_VEL_TRANSFORM__PROFILE_CONFIG_HPP_

#include <cstdint>
#include <string>
#include <variant>

#include "fake_vel_transform/velocity_transform_core.hpp"

namespace fake_vel_transform {

enum class RuntimeMode : std::uint8_t { bench_loopback, hardware_smoke };

struct RuntimeConfig {
  const RuntimeMode mode;
  const TransformConfig transform;
};

struct BenchOptions {
  const std::string map_frame;
  const std::string base_frame;
  const double max_linear;
  const double max_angular;
  const double command_timeout_seconds;
  const double reference_timeout_seconds;
  const double static_spin;
  const bool forward_input_angular_z;
};

enum class ProfileErrorCode : std::uint8_t {
  unsupported_mode,
  missing_field,
  invalid_field,
  unsupported_schema,
  unsupported_profile_version,
  profile_not_configured,
  unsafe_limits
};

struct ProfileError {
  const ProfileErrorCode code;
  const std::string field;
};

using RuntimeConfigResult = std::variant<RuntimeConfig, ProfileError>;

RuntimeConfigResult make_bench_config(const BenchOptions &options);
RuntimeConfigResult load_hardware_config(const std::string &profile_path,
                                         double static_spin,
                                         bool forward_input_angular_z);

} // namespace fake_vel_transform

#endif
