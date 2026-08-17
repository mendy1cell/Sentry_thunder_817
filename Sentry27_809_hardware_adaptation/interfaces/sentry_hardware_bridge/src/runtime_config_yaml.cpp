// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include "runtime_config_yaml.hpp"

#include <charconv>
#include <cmath>
#include <iterator>
#include <optional>
#include <string_view>
#include <system_error>
#include <utility>

namespace sentry_hardware_bridge::detail {
namespace {

using NodeResult = std::variant<YAML::Node, ConfigError>;

NodeResult required_node(const YAML::Node &root,
                         const std::initializer_list<std::string_view> path,
                         const std::string &field) {
  const auto descend =
      [&field, end = path.end()](const auto &self, const YAML::Node &node,
                                 const auto current) -> NodeResult {
    if (current == end) {
      return node;
    }
    if (!node.IsMap()) {
      return ConfigError{ConfigErrorCode::invalid_field, field};
    }
    const YAML::Node child = node[std::string(*current)];
    if (!child || !child.IsDefined()) {
      return ConfigError{ConfigErrorCode::missing_field, field};
    }
    return self(self, child, std::next(current));
  };
  return descend(descend, root, path.begin());
}

ConfigError invalid(std::string field) {
  return {ConfigErrorCode::invalid_field, std::move(field)};
}

bool has_string_tag(const YAML::Node &node) {
  return node.Tag() == "!" || node.Tag() == "tag:yaml.org,2002:str";
}

bool scan_integer_part(const std::string_view scalar, std::size_t &position) {
  if (position == scalar.size()) {
    return false;
  }
  if (scalar[position] == '0') {
    ++position;
    return position == scalar.size() || scalar[position] == '.';
  }
  if (scalar[position] < '1' || scalar[position] > '9') {
    return false;
  }
  while (position < scalar.size() && scalar[position] >= '0' &&
         scalar[position] <= '9') {
    ++position;
  }
  return true;
}

bool canonical_integer(const std::string_view scalar) {
  std::size_t position = 0U;
  return scan_integer_part(scalar, position) && position == scalar.size();
}

bool canonical_decimal(const std::string_view scalar) {
  std::size_t position = 0U;
  if (!scalar.empty() && scalar.front() == '-') {
    ++position;
  }
  if (!scan_integer_part(scalar, position)) {
    return false;
  }
  if (position == scalar.size()) {
    return true;
  }
  if (scalar[position] != '.') {
    return false;
  }
  ++position;
  const auto fraction_start = position;
  while (position < scalar.size() && scalar[position] >= '0' &&
         scalar[position] <= '9') {
    ++position;
  }
  return position > fraction_start && position == scalar.size();
}

template <typename Value>
std::optional<Value>
parse_plain_number(const YAML::Node &node,
                   bool (*accepts_lexeme)(std::string_view)) {
  if (!node.IsScalar() || node.Tag() != "?") {
    return std::nullopt;
  }
  const std::string &scalar = node.Scalar();
  if (!accepts_lexeme(scalar)) {
    return std::nullopt;
  }
  Value value{};
  const auto result =
      std::from_chars(scalar.data(), scalar.data() + scalar.size(), value);
  if (result.ec != std::errc{} || result.ptr != scalar.data() + scalar.size()) {
    return std::nullopt;
  }
  return value;
}

} // namespace

StrictScalarResult<bool>
strict_bool(const YAML::Node &root,
            const std::initializer_list<std::string_view> path,
            std::string field) {
  const auto result = required_node(root, path, field);
  if (std::holds_alternative<ConfigError>(result)) {
    return std::get<ConfigError>(result);
  }
  const YAML::Node &node = std::get<YAML::Node>(result);
  if (!node.IsScalar() || node.Tag() != "?") {
    return invalid(std::move(field));
  }
  if (node.Scalar() == "true") {
    return true;
  }
  if (node.Scalar() == "false") {
    return false;
  }
  return invalid(std::move(field));
}

StrictScalarResult<std::string>
strict_string(const YAML::Node &root,
              const std::initializer_list<std::string_view> path,
              std::string field) {
  const auto result = required_node(root, path, field);
  if (std::holds_alternative<ConfigError>(result)) {
    return std::get<ConfigError>(result);
  }
  const YAML::Node &node = std::get<YAML::Node>(result);
  if (!node.IsScalar() || !has_string_tag(node)) {
    return invalid(std::move(field));
  }
  return node.Scalar();
}

StrictScalarResult<int>
strict_integer(const YAML::Node &root,
               const std::initializer_list<std::string_view> path,
               std::string field) {
  const auto result = required_node(root, path, field);
  if (std::holds_alternative<ConfigError>(result)) {
    return std::get<ConfigError>(result);
  }
  const auto value =
      parse_plain_number<int>(std::get<YAML::Node>(result), canonical_integer);
  if (!value) {
    return invalid(std::move(field));
  }
  return *value;
}

StrictScalarResult<double>
strict_finite_double(const YAML::Node &root,
                     const std::initializer_list<std::string_view> path,
                     std::string field) {
  const auto result = required_node(root, path, field);
  if (std::holds_alternative<ConfigError>(result)) {
    return std::get<ConfigError>(result);
  }
  const auto value = parse_plain_number<double>(std::get<YAML::Node>(result),
                                                canonical_decimal);
  if (!value || !std::isfinite(*value)) {
    return invalid(std::move(field));
  }
  return *value;
}

} // namespace sentry_hardware_bridge::detail
