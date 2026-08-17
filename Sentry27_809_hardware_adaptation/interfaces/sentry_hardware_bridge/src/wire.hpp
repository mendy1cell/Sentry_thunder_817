#ifndef SENTRY_HARDWARE_BRIDGE__SRC__WIRE_HPP_
#define SENTRY_HARDWARE_BRIDGE__SRC__WIRE_HPP_

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>

#include "sentry_hardware_bridge/byte_view.hpp"

namespace sentry_hardware_bridge::wire {

static_assert(sizeof(float) == 4U);
static_assert(std::numeric_limits<float>::is_iec559);

inline std::uint16_t read_u16(const ByteView bytes,
                              const std::size_t offset) noexcept {
  return static_cast<std::uint16_t>(bytes.data[offset]) |
         static_cast<std::uint16_t>(
             static_cast<std::uint16_t>(bytes.data[offset + 1U]) << 8U);
}

inline std::uint32_t read_u32(const ByteView bytes,
                              const std::size_t offset) noexcept {
  return static_cast<std::uint32_t>(bytes.data[offset]) |
         (static_cast<std::uint32_t>(bytes.data[offset + 1U]) << 8U) |
         (static_cast<std::uint32_t>(bytes.data[offset + 2U]) << 16U) |
         (static_cast<std::uint32_t>(bytes.data[offset + 3U]) << 24U);
}

inline float read_f32(const ByteView bytes, const std::size_t offset) noexcept {
  const std::uint32_t bits = read_u32(bytes, offset);
  float value = 0.0F;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

} // namespace sentry_hardware_bridge::wire

#endif
