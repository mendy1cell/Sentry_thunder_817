// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
// Modified 2026 Thunder Team

#include "sentry_hardware_bridge/packets.hpp"

namespace sentry_hardware_bridge {

PacketKind packet_kind(const std::uint8_t header) noexcept {
  switch (header) {
  case 0x5AU:
    return PacketKind::vision_state;
  case 0x5EU:
    return PacketKind::gimbal_state;
  case 0x5BU:
    return PacketKind::all_robot_hp;
  case 0x5CU:
    return PacketKind::game_status;
  case 0x5DU:
    return PacketKind::robot_status;
  case 0x5FU:
    return PacketKind::chassis_odom;
  case 0x60U:
    return PacketKind::referee_self_ext;
  case 0x61U:
    return PacketKind::ally_position;
  case 0x62U:
    return PacketKind::field_event;
  case 0xA5U:
    return PacketKind::vision_target;
  case 0xA4U:
    return PacketKind::chassis_twist;
  case 0xA6U:
    return PacketKind::rune_command;
  case 0xA3U:
    return PacketKind::robot_control;
  default:
    return PacketKind::unknown;
  }
}

std::size_t packet_length(const PacketKind kind) noexcept {
  switch (kind) {
  case PacketKind::vision_state:
    return 28U;
  case PacketKind::gimbal_state:
    return 24U;
  case PacketKind::all_robot_hp:
    return 35U;
  case PacketKind::game_status:
    return 6U;
  case PacketKind::robot_status:
    return 10U;
  case PacketKind::chassis_odom:
    return 19U;
  case PacketKind::referee_self_ext:
    return 25U;
  case PacketKind::ally_position:
    return 36U;
  case PacketKind::field_event:
    return 28U;
  case PacketKind::vision_target:
    return 52U;
  case PacketKind::chassis_twist:
    return 27U;
  case PacketKind::rune_command:
    return 24U;
  case PacketKind::robot_control:
    return 16U;
  case PacketKind::unknown:
    return 0U;
  }
  return 0U;
}

std::uint8_t packet_header(const PacketKind kind) noexcept {
  switch (kind) {
  case PacketKind::vision_state:
    return 0x5AU;
  case PacketKind::gimbal_state:
    return 0x5EU;
  case PacketKind::all_robot_hp:
    return 0x5BU;
  case PacketKind::game_status:
    return 0x5CU;
  case PacketKind::robot_status:
    return 0x5DU;
  case PacketKind::chassis_odom:
    return 0x5FU;
  case PacketKind::referee_self_ext:
    return 0x60U;
  case PacketKind::ally_position:
    return 0x61U;
  case PacketKind::field_event:
    return 0x62U;
  case PacketKind::vision_target:
    return 0xA5U;
  case PacketKind::chassis_twist:
    return 0xA4U;
  case PacketKind::rune_command:
    return 0xA6U;
  case PacketKind::robot_control:
    return 0xA3U;
  case PacketKind::unknown:
    return 0U;
  }
  return 0U;
}

} // namespace sentry_hardware_bridge
