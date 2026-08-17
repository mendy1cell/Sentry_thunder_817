// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef SENTRY_HARDWARE_BRIDGE__MAPPING_HPP_
#define SENTRY_HARDWARE_BRIDGE__MAPPING_HPP_

#include <optional>
#include <string_view>
#include <variant>

#include "sentry_hardware_bridge/packets.hpp"

namespace sentry_hardware_bridge {

inline constexpr std::string_view kChassisTopic = "/control/chassis_cmd_vel";
inline constexpr std::string_view kChassisType = "geometry_msgs/msg/Twist";

struct MappingState {
  const std::optional<TeamColor> team_color;
};

struct GameStatusPatch {
  const std::uint16_t stage_time;
};

struct RobotStatusPatch {
  const std::uint8_t robot_id;
  const std::uint16_t current_hp;
};

struct TeamHpPatch {
  const std::uint16_t friend_hero;
  const std::uint16_t friend_engineer;
  const std::uint16_t friend_infantry3;
  const std::uint16_t friend_infantry4;
  const std::uint16_t friend_sentry;
  const std::uint16_t friend_outpost;
  const std::uint16_t friend_base;
  const std::uint16_t enemy_outpost_hp;
  const std::uint16_t enemy_base_hp;
};

enum class MappingErrorCode : std::uint8_t {
  missing_team_color,
  unknown_destination
};

struct MappingError {
  const MappingErrorCode code;
  const std::string_view field;
  const std::string_view context;
};

using TeamHpResult = std::variant<TeamHpPatch, MappingError>;

enum class UnsupportedReasonCode : std::uint8_t {
  unsupported_by_source_protocol
};

enum class UnsupportedBehavior : std::uint8_t {
  leave_unavailable_and_emit_diagnostic
};

enum class UnsupportedDetail : std::uint8_t {
  none,
  enum_semantics_unproven,
  legacy_decision_not_equivalent
};

struct SupportedFieldMetadata {
  const std::string_view destination;
  const std::string_view source;
  const bool requires_team_color;
};

struct UnsupportedFieldMetadata {
  const std::string_view destination;
  const UnsupportedReasonCode reason_code;
  const UnsupportedBehavior behavior;
  const std::string_view candidate_source;
  const UnsupportedDetail detail;
};

using FieldSupportResult = std::variant<SupportedFieldMetadata,
                                        UnsupportedFieldMetadata, MappingError>;

enum class ChassisComponent : std::uint8_t {
  linear_x,
  linear_y,
  linear_z,
  angular_x,
  angular_y,
  angular_z
};

struct ChassisFieldMapping {
  const std::string_view source;
  const std::string_view packet_field;
};

struct UnsupportedCapabilityMetadata {
  const std::string_view name;
  const UnsupportedReasonCode reason_code;
  const UnsupportedBehavior behavior;
};

using CapabilitySupportResult =
    std::variant<UnsupportedCapabilityMetadata, MappingError>;

MappingState observe_robot_status(const MappingState &state,
                                  const RobotStatus &status) noexcept;
GameStatusPatch map_game_status(const GameStatus &status) noexcept;
RobotStatusPatch map_robot_status(const RobotStatus &status) noexcept;
TeamHpResult map_team_hp(const MappingState &state,
                         const AllRobotHp &hp) noexcept;
FieldSupportResult query_field_support(std::string_view destination) noexcept;
ChassisFieldMapping chassis_field_mapping(ChassisComponent component) noexcept;
CapabilitySupportResult
query_capability_support(std::string_view name) noexcept;

} // namespace sentry_hardware_bridge

#endif
