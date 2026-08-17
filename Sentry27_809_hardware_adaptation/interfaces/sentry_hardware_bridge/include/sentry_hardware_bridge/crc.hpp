// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef SENTRY_HARDWARE_BRIDGE__CRC_HPP_
#define SENTRY_HARDWARE_BRIDGE__CRC_HPP_

#include <cstdint>

#include "sentry_hardware_bridge/byte_view.hpp"

namespace sentry_hardware_bridge {

std::uint16_t crc16(ByteView bytes) noexcept;

}

#endif
