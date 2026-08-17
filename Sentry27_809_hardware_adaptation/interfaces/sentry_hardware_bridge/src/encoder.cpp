// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include "sentry_hardware_bridge/encoder.hpp"

#include <cmath>
#include <cstring>

#include "encode_internal.hpp"
#include "sentry_hardware_bridge/crc.hpp"

namespace sentry_hardware_bridge::detail {

ProtocolError encode_error(const ProtocolErrorCode code, const PacketKind kind,
                           const std::string_view field,
                           const std::string_view context) noexcept {
  return ProtocolError{code, kind, packet_header(kind), field, context};
}

bool version_supported(const std::string_view schema_version) noexcept {
  return schema_version == kSupportedSchemaVersion;
}

bool finite(const float value) noexcept { return std::isfinite(value); }

std::vector<std::uint8_t> frame_for(const PacketKind kind) {
  std::vector<std::uint8_t> bytes(packet_length(kind), 0U);
  bytes[0] = packet_header(kind);
  return bytes;
}

void write_f32(std::vector<std::uint8_t> &bytes, const std::size_t offset,
               const float value) noexcept {
  static_assert(sizeof(float) == sizeof(std::uint32_t));
  static_assert(std::numeric_limits<float>::is_iec559);
  std::uint32_t bits = 0U;
  std::memcpy(&bits, &value, sizeof(bits));
  bytes[offset] = static_cast<std::uint8_t>(bits & 0xFFU);
  bytes[offset + 1U] = static_cast<std::uint8_t>((bits >> 8U) & 0xFFU);
  bytes[offset + 2U] = static_cast<std::uint8_t>((bits >> 16U) & 0xFFU);
  bytes[offset + 3U] = static_cast<std::uint8_t>((bits >> 24U) & 0xFFU);
}

EncodedFrame finish(std::vector<std::uint8_t> bytes) {
  const auto checksum = crc16({bytes.data(), bytes.size() - 2U});
  bytes[bytes.size() - 2U] = static_cast<std::uint8_t>(checksum & 0xFFU);
  bytes[bytes.size() - 1U] =
      static_cast<std::uint8_t>((checksum >> 8U) & 0xFFU);
  return EncodedFrame{std::move(bytes)};
}

} // namespace sentry_hardware_bridge::detail
