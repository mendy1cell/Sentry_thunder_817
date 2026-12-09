// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
// Modified 2026 Thunder Team

#include "sentry_hardware_bridge/encoder.hpp"

#include <array>
#include <utility>

#include "encode_internal.hpp"

namespace sentry_hardware_bridge {
namespace {

EncodeResult version_error(const PacketKind kind) {
  return detail::encode_error(ProtocolErrorCode::unsupported_version, kind,
                              "schema_version",
                              "schema version is not supported");
}

EncodeResult nonfinite_error(const PacketKind kind,
                             const std::string_view field) {
  return detail::encode_error(ProtocolErrorCode::nonfinite_value, kind, field,
                              "command value must be finite");
}

} // namespace

EncodeResult encode(const VisionTarget &packet,
                    const std::string_view schema_version) {
  constexpr PacketKind kind = PacketKind::vision_target;
  if (!detail::version_supported(schema_version)) {
    return version_error(kind);
  }
  if (packet.id > 7U) {
    return detail::encode_error(ProtocolErrorCode::out_of_range, kind, "id",
                                "must be <= 7");
  }
  if (packet.armors_num > 7U) {
    return detail::encode_error(ProtocolErrorCode::out_of_range, kind,
                                "armors_num", "must be <= 7");
  }
  const std::array<std::pair<float, std::string_view>, 12U> fields{
      {{packet.x.value, "x"},
       {packet.y.value, "y"},
       {packet.z.value, "z"},
       {packet.yaw.value, "yaw"},
       {packet.vx.value, "vx"},
       {packet.vy.value, "vy"},
       {packet.vz.value, "vz"},
       {packet.v_yaw.value, "v_yaw"},
       {packet.r1.value, "r1"},
       {packet.r2.value, "r2"},
       {packet.dz.value, "dz"},
       {packet.dz2.value, "dz2"}}};
  for (const auto &field : fields) {
    if (!detail::finite(field.first)) {
      return nonfinite_error(kind, field.second);
    }
  }
  auto bytes = detail::frame_for(kind);
  bytes[1] = static_cast<std::uint8_t>(
      (packet.tracking ? 1U : 0U) | (packet.allow_fire ? 2U : 0U) |
      (static_cast<std::uint8_t>(packet.id << 2U)) |
      (static_cast<std::uint8_t>(packet.armors_num << 5U)));
  const std::array<float, 12U> values{
      {packet.x.value, packet.y.value, packet.z.value, packet.yaw.value,
       packet.vx.value, packet.vy.value, packet.vz.value, packet.v_yaw.value,
       packet.r1.value, packet.r2.value, packet.dz.value, packet.dz2.value}};
  for (std::size_t index = 0U; index < values.size(); ++index) {
    detail::write_f32(bytes, 2U + index * 4U, values[index]);
  }
  return detail::finish(std::move(bytes));
}

EncodeResult encode(const RuneCommand &packet,
                    const std::string_view schema_version) {
  constexpr PacketKind kind = PacketKind::rune_command;
  if (!detail::version_supported(schema_version)) {
    return version_error(kind);
  }
  const std::array<std::pair<float, std::string_view>, 5U> fields{
      {{packet.yaw.value, "yaw"},
       {packet.pitch.value, "pitch"},
       {packet.yaw_diff.value, "yaw_diff"},
       {packet.pitch_diff.value, "pitch_diff"},
       {packet.distance.value, "distance"}}};
  for (const auto &field : fields) {
    if (!detail::finite(field.first)) {
      return nonfinite_error(kind, field.second);
    }
  }
  auto bytes = detail::frame_for(kind);
  for (std::size_t index = 0U; index < fields.size(); ++index) {
    detail::write_f32(bytes, 1U + index * 4U, fields[index].first);
  }
  bytes[21] = packet.fire_advice ? 1U : 0U;
  return detail::finish(std::move(bytes));
}

EncodeResult encode(const RobotControl &packet,
                    const std::string_view schema_version) {
  constexpr PacketKind kind = PacketKind::robot_control;
  if (!detail::version_supported(schema_version)) {
    return version_error(kind);
  }
  if (packet.gimbal_mode > kGimbalModeLockBearing) {
    return detail::encode_error(ProtocolErrorCode::out_of_range, kind,
                                "gimbal_mode",
                                "gimbal_mode must be 0, 1, or 2");
  }
  if (packet.chassis_spin_mode > kChassisSpinModeConstant) {
    return detail::encode_error(ProtocolErrorCode::out_of_range, kind,
                                "chassis_spin_mode",
                                "spin mode must be 0 (sine) or 1 (constant)");
  }
  if (!detail::finite(packet.chassis_spin_velocity.value)) {
    return nonfinite_error(kind, "chassis_spin_vel");
  }
  if (!detail::finite(packet.gaze_yaw_world.value)) {
    return nonfinite_error(kind, "gaze_yaw_world");
  }
  if (!detail::finite(packet.sector_half_span.value)) {
    return nonfinite_error(kind, "sector_half_span");
  }
  if (packet.sector_half_span.value < 0.0F ||
      packet.sector_half_span.value > kMaxSectorHalfSpanRad) {
    return detail::encode_error(ProtocolErrorCode::out_of_range, kind,
                                "sector_half_span",
                                "sector_half_span must be in [0, pi]");
  }
  auto bytes = detail::frame_for(kind);
  bytes[1] = static_cast<std::uint8_t>(
      (packet.gimbal_mode & 0x03U) |
      ((packet.chassis_spin_mode & 0x01U) << 2U));
  detail::write_f32(bytes, 2U, packet.chassis_spin_velocity.value);
  detail::write_f32(bytes, 6U, packet.gaze_yaw_world.value);
  detail::write_f32(bytes, 10U, packet.sector_half_span.value);
  return detail::finish(std::move(bytes));
}

} // namespace sentry_hardware_bridge
