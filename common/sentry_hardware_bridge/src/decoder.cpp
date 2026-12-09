// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
// Modified 2026 Thunder Team

#include "sentry_hardware_bridge/decoder.hpp"

#include "decode_internal.hpp"
#include "sentry_hardware_bridge/crc.hpp"
#include "wire.hpp"
#include <cmath>

namespace sentry_hardware_bridge {
namespace {

ProtocolError error(const ProtocolErrorCode code, const PacketKind kind,
                    const std::uint8_t header, const std::string_view field,
                    const std::string_view context) {
  return ProtocolError{code, kind, header, field, context};
}

} // namespace

namespace detail {

std::optional<ProtocolError>
validate_finite(const ByteView frame, const PacketKind kind,
                const std::initializer_list<FloatField> fields) noexcept {
  for (const auto &field : fields) {
    if (!std::isfinite(wire::read_f32(frame, field.first))) {
      return ProtocolError{ProtocolErrorCode::nonfinite_value, kind,
                           frame.data[0], field.second,
                           "float32 must be finite"};
    }
  }
  return std::nullopt;
}

} // namespace detail

DecodeResult decode(const ByteView frame,
                    const std::string_view schema_version) noexcept {
  if (schema_version != kSupportedSchemaVersion) {
    return error(ProtocolErrorCode::unsupported_version, PacketKind::unknown,
                 0U, "schema_version", "schema version is not supported");
  }
  if (frame.data == nullptr && frame.size != 0U) {
    return error(ProtocolErrorCode::invalid_byte_view, PacketKind::unknown, 0U,
                 "frame", "nonzero size with null data");
  }
  if (frame.size == 0U) {
    return error(ProtocolErrorCode::empty_frame, PacketKind::unknown, 0U,
                 "frame", "frame is empty");
  }
  const std::uint8_t header = frame.data[0];
  const PacketKind kind = packet_kind(header);
  if (kind == PacketKind::unknown) {
    return error(ProtocolErrorCode::unknown_header, kind, header, "header",
                 "unknown packet header");
  }
  if (frame.size != packet_length(kind)) {
    return error(ProtocolErrorCode::length_mismatch, kind, header, "length",
                 "frame length does not match header");
  }
  const auto expected = wire::read_u16(frame, frame.size - 2U);
  if (crc16({frame.data, frame.size - 2U}) != expected) {
    return error(ProtocolErrorCode::bad_crc, kind, header, "checksum",
                 "CRC16 mismatch");
  }
  switch (kind) {
  case PacketKind::vision_state:
  case PacketKind::gimbal_state:
  case PacketKind::all_robot_hp:
  case PacketKind::game_status:
  case PacketKind::robot_status:
  case PacketKind::chassis_odom:
  case PacketKind::referee_self_ext:
  case PacketKind::ally_position:
  case PacketKind::field_event:
    return detail::decode_rx(frame, kind);
  case PacketKind::vision_target:
  case PacketKind::chassis_twist:
  case PacketKind::rune_command:
  case PacketKind::robot_control:
    return detail::decode_tx(frame, kind);
  case PacketKind::unknown:
    return error(ProtocolErrorCode::unknown_header, kind, header, "header",
                 "unknown packet");
  }
  return error(ProtocolErrorCode::unknown_header, kind, header, "header",
               "unknown packet");
}

} // namespace sentry_hardware_bridge
