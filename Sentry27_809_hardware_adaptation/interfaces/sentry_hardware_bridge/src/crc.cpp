// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include "sentry_hardware_bridge/crc.hpp"

namespace sentry_hardware_bridge {

std::uint16_t crc16(const ByteView bytes) noexcept {
  std::uint16_t checksum = 0xFFFFU;
  for (std::size_t index = 0U; index < bytes.size; ++index) {
    checksum = static_cast<std::uint16_t>(checksum ^ bytes.data[index]);
    for (std::uint8_t bit = 0U; bit < 8U; ++bit) {
      checksum = (checksum & 1U) != 0U
                     ? static_cast<std::uint16_t>((checksum >> 1U) ^ 0x8408U)
                     : static_cast<std::uint16_t>(checksum >> 1U);
    }
  }
  return checksum;
}

} // namespace sentry_hardware_bridge
