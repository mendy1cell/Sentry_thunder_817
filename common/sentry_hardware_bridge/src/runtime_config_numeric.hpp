// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef SENTRY_HARDWARE_BRIDGE__RUNTIME_CONFIG_NUMERIC_HPP_
#define SENTRY_HARDWARE_BRIDGE__RUNTIME_CONFIG_NUMERIC_HPP_

#include <chrono>
#include <optional>

namespace sentry_hardware_bridge::detail {

std::optional<std::chrono::milliseconds> checked_milliseconds(double seconds);
std::optional<float> checked_float(double value);
std::optional<float> conservative_float(double value);

} // namespace sentry_hardware_bridge::detail

#endif
