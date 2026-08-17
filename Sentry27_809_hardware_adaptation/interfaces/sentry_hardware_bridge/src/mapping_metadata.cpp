// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include "sentry_hardware_bridge/mapping.hpp"

#include <array>

namespace sentry_hardware_bridge {
namespace {

struct SupportedRecord {
  const std::string_view destination;
  const std::string_view source;
  const bool needs_team;
};

constexpr std::array<SupportedRecord, 12U> kSupported{
    {{"Refree.stage_time", "game_status.stage_remain_time", false},
     {"Refree.friend_hero", "all_robot_hp.{red_1_robot_hp|blue_1_robot_hp}",
      true},
     {"Refree.friend_engineer", "all_robot_hp.{red_2_robot_hp|blue_2_robot_hp}",
      true},
     {"Refree.friend_infantry3",
      "all_robot_hp.{red_3_robot_hp|blue_3_robot_hp}", true},
     {"Refree.friend_infantry4",
      "all_robot_hp.{red_4_robot_hp|blue_4_robot_hp}", true},
     {"Refree.friend_sentry", "all_robot_hp.{red_7_robot_hp|blue_7_robot_hp}",
      true},
     {"Refree.friend_outpost", "all_robot_hp.{red_outpost_hp|blue_outpost_hp}",
      true},
     {"Refree.friend_base", "all_robot_hp.{red_base_hp|blue_base_hp}", true},
     {"Refree.enemy_outpost_hp",
      "all_robot_hp.{blue_outpost_hp|red_outpost_hp}", true},
     {"Refree.enemy_base_hp", "all_robot_hp.{blue_base_hp|red_base_hp}", true},
     {"Refree.robot_id", "robot_status.robot_id", false},
     {"Refree.current_hp", "robot_status.current_hp", false}}};

constexpr std::array<std::string_view, 50U> kUnsupported{
    {"Refree.competition_type",
     "Refree.competition_stage",
     "Refree.dart_target",
     "Refree.small_energy_state",
     "Refree.big_energy_state",
     "Refree.status_supply_non_overlap",
     "Refree.status_supply_overlap",
     "Refree.status_supply_occupied",
     "Refree.energy_activation",
     "Refree.highland_status",
     "Refree.trapezoid_status",
     "Refree.dart_hit_time",
     "Refree.center_control",
     "Refree.robot_level",
     "Refree.max_hp",
     "Refree.cooling_rate",
     "Refree.heat_limit",
     "Refree.chassis_heat_limit",
     "Refree.position_x",
     "Refree.position_y",
     "Refree.orientation",
     "Refree.bullet_17mm",
     "Refree.bullet_42mm",
     "Refree.remaining_gold",
     "Refree.projectile_allowance_fortress",
     "Refree.hero_x",
     "Refree.hero_y",
     "Refree.engineer_x",
     "Refree.engineer_y",
     "Refree.infantry3_x",
     "Refree.infantry3_y",
     "Refree.infantry4_x",
     "Refree.infantry4_y",
     "Refree.sentry_bullet_allowance",
     "Refree.sentry_remote_bullet_count",
     "Refree.sentry_remote_hp_count",
     "Refree.sentry_confirm_revive",
     "Refree.sentry_immediate_revive",
     "Refree.sentry_revive_cost",
     "Refree.energy_mechanism_available",
     "Refree.additional_status_bit0",
     "Refree.additional_status_bits1_11",
     "Refree.additional_status_bits12_15",
     "Radar.robot_1_position",
     "Tovision.control_mode",
     "Tovision.sight_mode",
     "Tovision.hit_priority",
     "Tovision.dishit",
     "Tovision.expect_spin_degree",
     "Tovision.is_arrived"}};

UnsupportedFieldMetadata
unsupported_metadata(const std::string_view destination) noexcept {
  if (destination == "Refree.competition_stage") {
    return {destination, UnsupportedReasonCode::unsupported_by_source_protocol,
            UnsupportedBehavior::leave_unavailable_and_emit_diagnostic,
            "game_status.game_progress",
            UnsupportedDetail::enum_semantics_unproven};
  }
  if (destination.substr(0U, 9U) == "Tovision.") {
    return {destination, UnsupportedReasonCode::unsupported_by_source_protocol,
            UnsupportedBehavior::leave_unavailable_and_emit_diagnostic, "",
            UnsupportedDetail::legacy_decision_not_equivalent};
  }
  return {destination, UnsupportedReasonCode::unsupported_by_source_protocol,
          UnsupportedBehavior::leave_unavailable_and_emit_diagnostic, "",
          UnsupportedDetail::none};
}

} // namespace

FieldSupportResult
query_field_support(const std::string_view destination) noexcept {
  for (const auto &record : kSupported) {
    if (record.destination == destination) {
      return SupportedFieldMetadata{record.destination, record.source,
                                    record.needs_team};
    }
  }
  for (const auto field : kUnsupported) {
    if (field == destination) {
      return unsupported_metadata(field);
    }
  }
  return MappingError{MappingErrorCode::unknown_destination, destination,
                      "destination is outside the frozen HERO mapping"};
}

ChassisFieldMapping
chassis_field_mapping(const ChassisComponent component) noexcept {
  switch (component) {
  case ChassisComponent::linear_x:
    return {"/control/chassis_cmd_vel.linear_x", "chassis_twist.linear_x"};
  case ChassisComponent::linear_y:
    return {"/control/chassis_cmd_vel.linear_y", "chassis_twist.linear_y"};
  case ChassisComponent::linear_z:
    return {"/control/chassis_cmd_vel.linear_z", "chassis_twist.linear_z"};
  case ChassisComponent::angular_x:
    return {"/control/chassis_cmd_vel.angular_x", "chassis_twist.angular_x"};
  case ChassisComponent::angular_y:
    return {"/control/chassis_cmd_vel.angular_y", "chassis_twist.angular_y"};
  case ChassisComponent::angular_z:
    return {"/control/chassis_cmd_vel.angular_z", "chassis_twist.angular_z"};
  }
  return {"", ""};
}

CapabilitySupportResult
query_capability_support(const std::string_view name) noexcept {
  if (name == "trigger_point") {
    return UnsupportedCapabilityMetadata{
        name, UnsupportedReasonCode::unsupported_by_source_protocol,
        UnsupportedBehavior::leave_unavailable_and_emit_diagnostic};
  }
  return MappingError{MappingErrorCode::unknown_destination, name,
                      "capability is outside the frozen HERO mapping"};
}

} // namespace sentry_hardware_bridge
