// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include "profile_numeric.hpp"

#include <cmath>
#include <limits>

namespace fake_vel_transform::detail {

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

} // namespace fake_vel_transform::detail
