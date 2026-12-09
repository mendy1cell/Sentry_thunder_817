// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
// Modified 2026 Thunder Team

#include "decode_internal.hpp"

#include "wire.hpp"

namespace sentry_hardware_bridge::detail {
namespace {

DecodeResult decode_vision_target(const ByteView frame) noexcept {
  if (const auto invalid = validate_finite(frame, PacketKind::vision_target,
                                           {{2U, "x"},
                                            {6U, "y"},
                                            {10U, "z"},
                                            {14U, "yaw"},
                                            {18U, "vx"},
                                            {22U, "vy"},
                                            {26U, "vz"},
                                            {30U, "v_yaw"},
                                            {34U, "r1"},
                                            {38U, "r2"},
                                            {42U, "dz"},
                                            {46U, "dz2"}})) {
    return *invalid;
  }
  const std::uint8_t flags = frame.data[1];
  return Packet{VisionTarget{
      (flags & 0x01U) != 0U, (flags & 0x02U) != 0U,
      static_cast<std::uint8_t>((flags >> 2U) & 0x07U),
      static_cast<std::uint8_t>((flags >> 5U) & 0x07U),
      Meters{wire::read_f32(frame, 2U)}, Meters{wire::read_f32(frame, 6U)},
      Meters{wire::read_f32(frame, 10U)}, Radians{wire::read_f32(frame, 14U)},
      MetersPerSecond{wire::read_f32(frame, 18U)},
      MetersPerSecond{wire::read_f32(frame, 22U)},
      MetersPerSecond{wire::read_f32(frame, 26U)},
      RadiansPerSecond{wire::read_f32(frame, 30U)},
      Meters{wire::read_f32(frame, 34U)}, Meters{wire::read_f32(frame, 38U)},
      Meters{wire::read_f32(frame, 42U)}, Meters{wire::read_f32(frame, 46U)}}};
}

DecodeResult decode_twist(const ByteView frame) noexcept {
  if (const auto invalid = validate_finite(frame, PacketKind::chassis_twist,
                                           {{1U, "linear_x"},
                                            {5U, "linear_y"},
                                            {9U, "linear_z"},
                                            {13U, "angular_x"},
                                            {17U, "angular_y"},
                                            {21U, "angular_z"}})) {
    return *invalid;
  }
  return Packet{ChassisTwist{MetersPerSecond{wire::read_f32(frame, 1U)},
                             MetersPerSecond{wire::read_f32(frame, 5U)},
                             MetersPerSecond{wire::read_f32(frame, 9U)},
                             RadiansPerSecond{wire::read_f32(frame, 13U)},
                             RadiansPerSecond{wire::read_f32(frame, 17U)},
                             RadiansPerSecond{wire::read_f32(frame, 21U)}}};
}

DecodeResult decode_rune(const ByteView frame) noexcept {
  if (frame.data[21] > 1U) {
    return ProtocolError{ProtocolErrorCode::invalid_bool,
                         PacketKind::rune_command, frame.data[0], "fire_advice",
                         "bool must be zero or one"};
  }
  if (const auto invalid = validate_finite(frame, PacketKind::rune_command,
                                           {{1U, "yaw"},
                                            {5U, "pitch"},
                                            {9U, "yaw_diff"},
                                            {13U, "pitch_diff"},
                                            {17U, "distance"}})) {
    return *invalid;
  }
  return Packet{RuneCommand{
      Radians{wire::read_f32(frame, 1U)}, Radians{wire::read_f32(frame, 5U)},
      Radians{wire::read_f32(frame, 9U)}, Radians{wire::read_f32(frame, 13U)},
      Meters{wire::read_f32(frame, 17U)}, frame.data[21] != 0U}};
}

DecodeResult decode_control(const ByteView frame) noexcept {
  const std::uint8_t flags = frame.data[1];
  if ((flags & 0xF8U) != 0U) {
    return ProtocolError{ProtocolErrorCode::reserved_bits_set,
                         PacketKind::robot_control, frame.data[0], "flags",
                         "reserved flag bits must be zero"};
  }
  const auto gimbal_mode = static_cast<std::uint8_t>(flags & 0x03U);
  if (gimbal_mode > kGimbalModeLockBearing) {
    return ProtocolError{ProtocolErrorCode::out_of_range,
                         PacketKind::robot_control, frame.data[0],
                         "gimbal_mode", "gimbal_mode must be 0, 1, or 2"};
  }
  if (const auto invalid = validate_finite(frame, PacketKind::robot_control,
                                           {{2U, "chassis_spin_vel"},
                                            {6U, "gaze_yaw_world"},
                                            {10U, "sector_half_span"}})) {
    return *invalid;
  }
  const float sector_half_span = wire::read_f32(frame, 10U);
  if (sector_half_span < 0.0F || sector_half_span > kMaxSectorHalfSpanRad) {
    return ProtocolError{ProtocolErrorCode::out_of_range,
                         PacketKind::robot_control, frame.data[0],
                         "sector_half_span",
                         "sector_half_span must be in [0, pi]"};
  }
  return Packet{RobotControl{gimbal_mode,
                             RadiansPerSecond{wire::read_f32(frame, 2U)},
                             static_cast<std::uint8_t>((flags >> 2U) & 0x01U),
                             Radians{wire::read_f32(frame, 6U)},
                             Radians{sector_half_span}}};
}

} // namespace

DecodeResult decode_tx(const ByteView frame, const PacketKind kind) noexcept {
  switch (kind) {
  case PacketKind::vision_target:
    return decode_vision_target(frame);
  case PacketKind::chassis_twist:
    return decode_twist(frame);
  case PacketKind::rune_command:
    return decode_rune(frame);
  case PacketKind::robot_control:
    return decode_control(frame);
  case PacketKind::vision_state:
  case PacketKind::gimbal_state:
  case PacketKind::all_robot_hp:
  case PacketKind::game_status:
  case PacketKind::robot_status:
  case PacketKind::chassis_odom:
  case PacketKind::referee_self_ext:
  case PacketKind::ally_position:
  case PacketKind::field_event:
  case PacketKind::unknown:
    return ProtocolError{ProtocolErrorCode::unknown_header, kind, frame.data[0],
                         "header", "not a TX packet"};
  }
  return ProtocolError{ProtocolErrorCode::unknown_header, kind, frame.data[0],
                       "header", "not a TX packet"};
}

} // namespace sentry_hardware_bridge::detail
