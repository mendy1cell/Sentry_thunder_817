// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
// Modified 2026 Thunder Team

#include "decode_internal.hpp"

#include "wire.hpp"

namespace sentry_hardware_bridge::detail {
namespace {

DecodeResult decode_vision(const ByteView frame) noexcept {
  if ((frame.data[1] & 0xC0U) != 0U) {
    return ProtocolError{ProtocolErrorCode::reserved_bits_set,
                         PacketKind::vision_state, frame.data[0], "reserved",
                         "bits 6..7 must be zero"};
  }
  if (const auto invalid = validate_finite(frame, PacketKind::vision_state,
                                           {{2U, "roll"},
                                            {6U, "pitch"},
                                            {10U, "yaw"},
                                            {14U, "aim_x"},
                                            {18U, "aim_y"},
                                            {22U, "aim_z"}})) {
    return *invalid;
  }
  const std::uint8_t flags = frame.data[1];
  return Packet{VisionState{
      (flags & 0x01U) == 0U ? DetectColor::red : DetectColor::blue,
      (flags & 0x02U) != 0U, (flags & 0x04U) != 0U, (flags & 0x08U) != 0U,
      (flags & 0x10U) != 0U, (flags & 0x20U) != 0U,
      Radians{wire::read_f32(frame, 2U)}, Radians{wire::read_f32(frame, 6U)},
      Radians{wire::read_f32(frame, 10U)}, Meters{wire::read_f32(frame, 14U)},
      Meters{wire::read_f32(frame, 18U)}, Meters{wire::read_f32(frame, 22U)}}};
}

DecodeResult decode_gimbal(const ByteView frame) noexcept {
  if ((frame.data[1] & 0xFEU) != 0U) {
    return ProtocolError{ProtocolErrorCode::reserved_bits_set,
                         PacketKind::gimbal_state, frame.data[0], "reserved",
                         "bits 1..7 must be zero"};
  }
  if (const auto invalid = validate_finite(frame, PacketKind::gimbal_state,
                                           {{2U, "roll"},
                                            {6U, "pitch"},
                                            {10U, "small_yaw_abs"},
                                            {14U, "big_yaw_abs"},
                                            {18U, "small_yaw_rel"}})) {
    return *invalid;
  }
  return Packet{GimbalState{
      (frame.data[1] & 0x01U) != 0U, Radians{wire::read_f32(frame, 2U)},
      Radians{wire::read_f32(frame, 6U)}, Radians{wire::read_f32(frame, 10U)},
      Radians{wire::read_f32(frame, 14U)},
      Radians{wire::read_f32(frame, 18U)}}};
}

DecodeResult decode_all_hp(const ByteView frame) noexcept {
  return Packet{
      AllRobotHp{wire::read_u16(frame, 1U), wire::read_u16(frame, 3U),
                 wire::read_u16(frame, 5U), wire::read_u16(frame, 7U),
                 wire::read_u16(frame, 9U), wire::read_u16(frame, 11U),
                 wire::read_u16(frame, 13U), wire::read_u16(frame, 15U),
                 wire::read_u16(frame, 17U), wire::read_u16(frame, 19U),
                 wire::read_u16(frame, 21U), wire::read_u16(frame, 23U),
                 wire::read_u16(frame, 25U), wire::read_u16(frame, 27U),
                 wire::read_u16(frame, 29U), wire::read_u16(frame, 31U)}};
}

DecodeResult decode_robot_status(const ByteView frame) noexcept {
  if (frame.data[6] > 1U) {
    return ProtocolError{ProtocolErrorCode::invalid_bool,
                         PacketKind::robot_status, frame.data[0], "team_color",
                         "bool must be zero or one"};
  }
  if (frame.data[7] > 1U) {
    return ProtocolError{ProtocolErrorCode::invalid_bool,
                         PacketKind::robot_status, frame.data[0], "is_attacked",
                         "bool must be zero or one"};
  }
  return Packet{RobotStatus{
      frame.data[1], wire::read_u16(frame, 2U), wire::read_u16(frame, 4U),
      frame.data[6] == 0U ? TeamColor::red : TeamColor::blue,
      frame.data[7] != 0U}};
}

DecodeResult decode_chassis_odom(const ByteView frame) noexcept {
  if (const auto invalid = validate_finite(frame, PacketKind::chassis_odom,
                                           {{5U, "linear_x"},
                                            {9U, "linear_y"},
                                            {13U, "angular_z"}})) {
    return *invalid;
  }
  return Packet{ChassisOdom{frame.data[1], frame.data[2], frame.data[3],
                            frame.data[4],
                            MetersPerSecond{wire::read_f32(frame, 5U)},
                            MetersPerSecond{wire::read_f32(frame, 9U)},
                            RadiansPerSecond{wire::read_f32(frame, 13U)}}};
}

DecodeResult decode_referee_self_ext(const ByteView frame) noexcept {
  if ((frame.data[1] & 0xF0U) != 0U) {
    return ProtocolError{ProtocolErrorCode::reserved_bits_set,
                         PacketKind::referee_self_ext, frame.data[0],
                         "reserved", "bits 4..7 must be zero"};
  }
  return Packet{RefereeSelfExt{
      frame.data[1], wire::read_u16(frame, 2U), wire::read_u16(frame, 4U),
      wire::read_u16(frame, 6U), wire::read_u16(frame, 8U),
      wire::read_u16(frame, 10U), wire::read_u32(frame, 12U),
      wire::read_u16(frame, 16U), frame.data[18], wire::read_u16(frame, 19U),
      wire::read_u16(frame, 21U)}};
}

DecodeResult decode_ally_position(const ByteView frame) noexcept {
  if ((frame.data[1] & 0xFEU) != 0U) {
    return ProtocolError{ProtocolErrorCode::reserved_bits_set,
                         PacketKind::ally_position, frame.data[0], "reserved",
                         "bits 1..7 must be zero"};
  }
  if (const auto invalid = validate_finite(frame, PacketKind::ally_position,
                                           {{2U, "hero_x"},
                                            {6U, "hero_y"},
                                            {10U, "engineer_x"},
                                            {14U, "engineer_y"},
                                            {18U, "standard_3_x"},
                                            {22U, "standard_3_y"},
                                            {26U, "standard_4_x"},
                                            {30U, "standard_4_y"}})) {
    return *invalid;
  }
  return Packet{AllyPosition{
      frame.data[1], Meters{wire::read_f32(frame, 2U)},
      Meters{wire::read_f32(frame, 6U)}, Meters{wire::read_f32(frame, 10U)},
      Meters{wire::read_f32(frame, 14U)}, Meters{wire::read_f32(frame, 18U)},
      Meters{wire::read_f32(frame, 22U)}, Meters{wire::read_f32(frame, 26U)},
      Meters{wire::read_f32(frame, 30U)}}};
}

DecodeResult decode_field_event(const ByteView frame) noexcept {
  if ((frame.data[1] & 0xF8U) != 0U) {
    return ProtocolError{ProtocolErrorCode::reserved_bits_set,
                         PacketKind::field_event, frame.data[0], "reserved",
                         "bits 3..7 must be zero"};
  }
  return Packet{FieldEvent{
      frame.data[1], wire::read_u32(frame, 2U), wire::read_u32(frame, 6U),
      wire::read_u32(frame, 10U), wire::read_u16(frame, 14U),
      wire::read_u16(frame, 16U), wire::read_u16(frame, 18U),
      wire::read_u16(frame, 20U),
      std::array<std::uint8_t, 4U>{frame.data[22], frame.data[23],
                                   frame.data[24], frame.data[25]}}};
}

} // namespace

DecodeResult decode_rx(const ByteView frame, const PacketKind kind) noexcept {
  switch (kind) {
  case PacketKind::vision_state:
    return decode_vision(frame);
  case PacketKind::gimbal_state:
    return decode_gimbal(frame);
  case PacketKind::all_robot_hp:
    return decode_all_hp(frame);
  case PacketKind::game_status:
    return Packet{GameStatus{frame.data[1], wire::read_u16(frame, 2U)}};
  case PacketKind::robot_status:
    return decode_robot_status(frame);
  case PacketKind::chassis_odom:
    return decode_chassis_odom(frame);
  case PacketKind::referee_self_ext:
    return decode_referee_self_ext(frame);
  case PacketKind::ally_position:
    return decode_ally_position(frame);
  case PacketKind::field_event:
    return decode_field_event(frame);
  case PacketKind::vision_target:
  case PacketKind::chassis_twist:
  case PacketKind::rune_command:
  case PacketKind::robot_control:
  case PacketKind::unknown:
    return ProtocolError{ProtocolErrorCode::unknown_header, kind, frame.data[0],
                         "header", "not an RX packet"};
  }
  return ProtocolError{ProtocolErrorCode::unknown_header, kind, frame.data[0],
                       "header", "not an RX packet"};
}

} // namespace sentry_hardware_bridge::detail
