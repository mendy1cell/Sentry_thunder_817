// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <array>
#include <cstdint>
#include <string_view>

#include <gtest/gtest.h>

#include "sentry_hardware_bridge/mapping.hpp"

namespace {

sentry_hardware_bridge::AllRobotHp hp() {
  return {101U, 102U, 103U, 104U, 105U, 106U, 107U, 108U,
          109U, 110U, 111U, 112U, 113U, 114U, 115U, 116U};
}

TEST(Mapping, GatesTeamHpUntilRobotStatusObserved) {
  // Given: frozen HP state and mapping state with no observed team color.
  const sentry_hardware_bridge::MappingState empty{std::nullopt};
  const sentry_hardware_bridge::RobotStatus blue_status{
      7U, 456U, 89U, sentry_hardware_bridge::TeamColor::blue, false};

  // When: HP is mapped before and after observing the valid robot status.
  const auto unavailable = sentry_hardware_bridge::map_team_hp(empty, hp());
  const auto state =
      sentry_hardware_bridge::observe_robot_status(empty, blue_status);
  const auto available = sentry_hardware_bridge::map_team_hp(state, hp());

  // Then: no patch exists before the dependency and the blue-team patch is
  // exact after it.
  EXPECT_TRUE(std::holds_alternative<sentry_hardware_bridge::MappingError>(
      unavailable));
  ASSERT_TRUE(
      std::holds_alternative<sentry_hardware_bridge::TeamHpPatch>(available));
  const auto &patch = std::get<sentry_hardware_bridge::TeamHpPatch>(available);
  EXPECT_EQ(patch.friend_hero, 109U);
  EXPECT_EQ(patch.friend_engineer, 110U);
  EXPECT_EQ(patch.friend_infantry3, 111U);
  EXPECT_EQ(patch.friend_infantry4, 112U);
  EXPECT_EQ(patch.friend_sentry, 114U);
  EXPECT_EQ(patch.friend_outpost, 115U);
  EXPECT_EQ(patch.friend_base, 116U);
  EXPECT_EQ(patch.enemy_outpost_hp, 107U);
  EXPECT_EQ(patch.enemy_base_hp, 108U);
}

TEST(Mapping, ProducesOnlyExactGameAndRobotPatches) {
  // Given: valid source packets containing both supported and unsupported
  // source fields.
  const sentry_hardware_bridge::GameStatus game{4U, 321U};
  const sentry_hardware_bridge::RobotStatus robot{
      7U, 456U, 89U, sentry_hardware_bridge::TeamColor::blue, true};

  // When: pure patches are produced.
  const auto game_patch = sentry_hardware_bridge::map_game_status(game);
  const auto robot_patch = sentry_hardware_bridge::map_robot_status(robot);

  // Then: only the three frozen destination values are represented.
  EXPECT_EQ(game_patch.stage_time, 321U);
  EXPECT_EQ(robot_patch.robot_id, 7U);
  EXPECT_EQ(robot_patch.current_hp, 456U);
}

TEST(Mapping, ClassifiesAllSixtyTwoFrozenDestinations) {
  // Given: every destination name independently copied from the current HERO
  // messages.
  constexpr std::array<std::string_view, 62U> fields{
      {"Refree.competition_type",
       "Refree.competition_stage",
       "Refree.stage_time",
       "Refree.dart_target",
       "Refree.small_energy_state",
       "Refree.big_energy_state",
       "Refree.friend_hero",
       "Refree.friend_engineer",
       "Refree.friend_infantry3",
       "Refree.friend_infantry4",
       "Refree.friend_sentry",
       "Refree.friend_outpost",
       "Refree.friend_base",
       "Refree.enemy_outpost_hp",
       "Refree.enemy_base_hp",
       "Refree.status_supply_non_overlap",
       "Refree.status_supply_overlap",
       "Refree.status_supply_occupied",
       "Refree.energy_activation",
       "Refree.highland_status",
       "Refree.trapezoid_status",
       "Refree.dart_hit_time",
       "Refree.center_control",
       "Refree.robot_id",
       "Refree.robot_level",
       "Refree.current_hp",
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

  // When: each field is queried through typed support metadata.
  std::size_t supported = 0U;
  std::size_t unsupported = 0U;
  for (const auto field : fields) {
    const auto result = sentry_hardware_bridge::query_field_support(field);
    supported +=
        std::holds_alternative<sentry_hardware_bridge::SupportedFieldMetadata>(
            result)
            ? 1U
            : 0U;
    unsupported += std::holds_alternative<
                       sentry_hardware_bridge::UnsupportedFieldMetadata>(result)
                       ? 1U
                       : 0U;
    EXPECT_FALSE(
        std::holds_alternative<sentry_hardware_bridge::MappingError>(result));
  }

  // Then: exactly twelve are supported and fifty carry explicit unsupported
  // metadata.
  EXPECT_EQ(supported, 12U);
  EXPECT_EQ(unsupported, 50U);
  const auto competition =
      sentry_hardware_bridge::query_field_support("Refree.competition_stage");
  const auto &metadata =
      std::get<sentry_hardware_bridge::UnsupportedFieldMetadata>(competition);
  EXPECT_EQ(metadata.reason_code,
            sentry_hardware_bridge::UnsupportedReasonCode::
                unsupported_by_source_protocol);
  EXPECT_EQ(metadata.candidate_source, "game_status.game_progress");
  EXPECT_EQ(metadata.detail,
            sentry_hardware_bridge::UnsupportedDetail::enum_semantics_unproven);
}

TEST(Mapping, ExposesExactChassisPairsAndUnsupportedTriggerPoint) {
  // Given: all six typed chassis components and the frozen unsupported
  // capability name.
  constexpr std::array<sentry_hardware_bridge::ChassisComponent, 6U> components{
      {sentry_hardware_bridge::ChassisComponent::linear_x,
       sentry_hardware_bridge::ChassisComponent::linear_y,
       sentry_hardware_bridge::ChassisComponent::linear_z,
       sentry_hardware_bridge::ChassisComponent::angular_x,
       sentry_hardware_bridge::ChassisComponent::angular_y,
       sentry_hardware_bridge::ChassisComponent::angular_z}};

  // When: exact chassis pairs and trigger-point support are queried.
  const std::array<sentry_hardware_bridge::ChassisFieldMapping, 6U> mappings{
      {sentry_hardware_bridge::chassis_field_mapping(components[0]),
       sentry_hardware_bridge::chassis_field_mapping(components[1]),
       sentry_hardware_bridge::chassis_field_mapping(components[2]),
       sentry_hardware_bridge::chassis_field_mapping(components[3]),
       sentry_hardware_bridge::chassis_field_mapping(components[4]),
       sentry_hardware_bridge::chassis_field_mapping(components[5])}};
  const auto trigger =
      sentry_hardware_bridge::query_capability_support("trigger_point");

  // Then: the topic/type, field pairs, and typed unsupported metadata match
  // Task 6.
  EXPECT_EQ(sentry_hardware_bridge::kChassisTopic, "/control/chassis_cmd_vel");
  EXPECT_EQ(sentry_hardware_bridge::kChassisType, "geometry_msgs/msg/Twist");
  EXPECT_EQ(mappings[0].source, "/control/chassis_cmd_vel.linear_x");
  EXPECT_EQ(mappings[0].packet_field, "chassis_twist.linear_x");
  EXPECT_EQ(mappings[5].source, "/control/chassis_cmd_vel.angular_z");
  EXPECT_EQ(mappings[5].packet_field, "chassis_twist.angular_z");
  ASSERT_TRUE(std::holds_alternative<
              sentry_hardware_bridge::UnsupportedCapabilityMetadata>(trigger));
  EXPECT_EQ(
      std::get<sentry_hardware_bridge::UnsupportedCapabilityMetadata>(trigger)
          .reason_code,
      sentry_hardware_bridge::UnsupportedReasonCode::
          unsupported_by_source_protocol);
}

} // namespace
