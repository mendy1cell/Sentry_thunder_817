// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef FAKE_VEL_TRANSFORM__PROFILE_NUMERIC_HPP_
#define FAKE_VEL_TRANSFORM__PROFILE_NUMERIC_HPP_

#include <chrono>
#include <optional>

namespace fake_vel_transform::detail {

std::optional<std::chrono::milliseconds> checked_milliseconds(double seconds);

} // namespace fake_vel_transform::detail

#endif
