// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef FAKE_VEL_TRANSFORM__PROFILE_YAML_HPP_
#define FAKE_VEL_TRANSFORM__PROFILE_YAML_HPP_

#include <initializer_list>
#include <string>
#include <string_view>
#include <variant>

#include <yaml-cpp/yaml.h>

#include "fake_vel_transform/profile_config.hpp"

namespace fake_vel_transform::detail {

template <typename Value>
using StrictScalarResult = std::variant<Value, ProfileError>;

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

} // namespace fake_vel_transform::detail

#endif
