// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include "runtime_config_numeric.hpp"

#include <cmath>
#include <limits>

namespace sentry_hardware_bridge::detail {

std::optional<std::chrono::milliseconds>
checked_milliseconds(const double seconds) {
  using Milliseconds = std::chrono::milliseconds;
  using MillisecondsRep = Milliseconds::rep;
  const long double count = static_cast<long double>(seconds) * 1000.0L;
  if (!std::isfinite(count) || count < 1.0L ||
      count > static_cast<long double>(
                  std::numeric_limits<MillisecondsRep>::max())) {
    return std::nullopt;
  }
  const auto narrowed = static_cast<MillisecondsRep>(count);
  if (narrowed < 1) {
    return std::nullopt;
  }
  return Milliseconds{narrowed};
}

std::optional<float> checked_float(const double value) {
  if (!std::isfinite(value) ||
      std::fabs(static_cast<long double>(value)) >
          static_cast<long double>(std::numeric_limits<float>::max())) {
    return std::nullopt;
  }
  auto narrowed = static_cast<float>(value);
  if (!std::isfinite(narrowed) || (value != 0.0 && narrowed == 0.0F)) {
    return std::nullopt;
  }
  return narrowed;
}

std::optional<float> conservative_float(const double value) {
  auto narrowed_result = checked_float(value);
  if (!narrowed_result) {
    return std::nullopt;
  }
  auto narrowed = *narrowed_result;
  if ((value > 0.0 && static_cast<double>(narrowed) > value) ||
      (value < 0.0 && static_cast<double>(narrowed) < value)) {
    narrowed = std::nextafter(narrowed, 0.0F);
  }
  if (value != 0.0 && narrowed == 0.0F) {
    return std::nullopt;
  }
  return narrowed;
}

} // namespace sentry_hardware_bridge::detail
