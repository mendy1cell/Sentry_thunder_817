// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef SENTRY_HARDWARE_BRIDGE__RUNTIME_CONFIG_YAML_HPP_
#define SENTRY_HARDWARE_BRIDGE__RUNTIME_CONFIG_YAML_HPP_

#include <initializer_list>
#include <string>
#include <string_view>
#include <variant>

#include <yaml-cpp/yaml.h>

#include "sentry_hardware_bridge/runtime_config.hpp"

namespace sentry_hardware_bridge::detail {

template <typename Value>
using StrictScalarResult = std::variant<Value, ConfigError>;

StrictScalarResult<bool>
strict_bool(const YAML::Node &root,
            std::initializer_list<std::string_view> path, std::string field);
StrictScalarResult<std::string>
strict_string(const YAML::Node &root,
              std::initializer_list<std::string_view> path, std::string field);
StrictScalarResult<int>
strict_integer(const YAML::Node &root,
               std::initializer_list<std::string_view> path, std::string field);
StrictScalarResult<double>
strict_finite_double(const YAML::Node &root,
                     std::initializer_list<std::string_view> path,
                     std::string field);

} // namespace sentry_hardware_bridge::detail

#endif
