// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <cmath>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <vector>

#include <gtest/gtest.h>

#include "sentry_hardware_bridge/decoder.hpp"

namespace {

using sentry_hardware_bridge::Packet;

std::vector<std::uint8_t> fixtures() {
  std::ifstream input(SENTRY_TEST_FIXTURE_PATH, std::ios::binary);
  return {std::istreambuf_iterator<char>(input),
          std::istreambuf_iterator<char>()};
}

Packet decode_fixture(const std::vector<std::uint8_t> &bytes,
                      const std::size_t offset, const std::size_t length) {
  const auto result = sentry_hardware_bridge::decode(
      {bytes.data() + offset, length},
      sentry_hardware_bridge::kSupportedSchemaVersion);
  EXPECT_TRUE(std::holds_alternative<Packet>(result));
  return std::get<Packet>(result);
}

TEST(DecodeFixtures, DecodesAllNineReceivePacketTypes) {
  // Given: all frozen v2 receive slices and hardcoded independent
  // expectations.
  const auto bytes = fixtures();
  ASSERT_EQ(bytes.size(), 357U);

  // When: each receive slice is decoded using the out-of-band schema identity.
  const auto vision = std::get<sentry_hardware_bridge::VisionState>(
      decode_fixture(bytes, 0U, 28U));
  const auto gimbal = std::get<sentry_hardware_bridge::GimbalState>(
      decode_fixture(bytes, 28U, 24U));
  const auto hp = std::get<sentry_hardware_bridge::AllRobotHp>(
      decode_fixture(bytes, 52U, 35U));
  const auto game = std::get<sentry_hardware_bridge::GameStatus>(
      decode_fixture(bytes, 87U, 6U));
  const auto robot = std::get<sentry_hardware_bridge::RobotStatus>(
      decode_fixture(bytes, 93U, 10U));
  const auto odom = std::get<sentry_hardware_bridge::ChassisOdom>(
      decode_fixture(bytes, 103U, 19U));
  const auto self_ext = std::get<sentry_hardware_bridge::RefereeSelfExt>(
      decode_fixture(bytes, 122U, 25U));
  const auto ally = std::get<sentry_hardware_bridge::AllyPosition>(
      decode_fixture(bytes, 147U, 36U));
  const auto field_event = std::get<sentry_hardware_bridge::FieldEvent>(
      decode_fixture(bytes, 183U, 28U));

  // Then: every receive payload preserves its exact frozen fields and units.
  EXPECT_EQ(vision.detect_color, sentry_hardware_bridge::DetectColor::blue);
  EXPECT_TRUE(vision.reset_tracker);
  EXPECT_TRUE(vision.rune_enable);
  EXPECT_TRUE(vision.select_relock);
  EXPECT_FALSE(vision.select_left);
  EXPECT_TRUE(vision.select_right);
  EXPECT_FLOAT_EQ(vision.roll.value, 1.25F);
  EXPECT_FLOAT_EQ(vision.pitch.value, -2.5F);
  EXPECT_FLOAT_EQ(vision.yaw.value, 3.75F);
  EXPECT_FLOAT_EQ(vision.aim_x.value, 4.5F);
  EXPECT_FLOAT_EQ(vision.aim_y.value, -5.5F);
  EXPECT_FLOAT_EQ(vision.aim_z.value, 6.5F);
  EXPECT_TRUE(gimbal.small_yaw_ready);
  EXPECT_FLOAT_EQ(gimbal.roll.value, 1.5F);
  EXPECT_FLOAT_EQ(gimbal.pitch.value, -2.25F);
  EXPECT_FLOAT_EQ(gimbal.small_yaw_abs.value, 3.5F);
  EXPECT_FLOAT_EQ(gimbal.big_yaw_abs.value, -4.75F);
  EXPECT_FLOAT_EQ(gimbal.small_yaw_rel.value, 5.125F);
  EXPECT_EQ(hp.red_1_robot_hp, 101U);
  EXPECT_EQ(hp.red_base_hp, 108U);
  EXPECT_EQ(hp.blue_1_robot_hp, 109U);
  EXPECT_EQ(hp.blue_base_hp, 116U);
  EXPECT_EQ(game.game_progress, 4U);
  EXPECT_EQ(game.stage_remain_time_seconds, 321U);
  EXPECT_EQ(robot.robot_id, 7U);
  EXPECT_EQ(robot.current_hp, 456U);
  EXPECT_EQ(robot.shooter_heat, 89U);
  EXPECT_EQ(robot.team_color, sentry_hardware_bridge::TeamColor::blue);
  EXPECT_FALSE(robot.is_attacked);
  EXPECT_EQ(odom.status_flags, 0x8DU);
  EXPECT_EQ(odom.motor_offline_mask, 0x12U);
  EXPECT_EQ(odom.power_scale_u8, 204U);
  EXPECT_EQ(odom.power_pred_w, 85U);
  EXPECT_FLOAT_EQ(odom.linear_x.value, 1.25F);
  EXPECT_FLOAT_EQ(odom.linear_y.value, -0.5F);
  EXPECT_FLOAT_EQ(odom.angular_z.value, 3.5F);
  EXPECT_EQ(self_ext.valid_flags, 0x0FU);
  EXPECT_EQ(self_ext.bullet_17mm, 250U);
  EXPECT_EQ(self_ext.remaining_gold_coin, 320U);
  EXPECT_EQ(self_ext.heat_limit, 400U);
  EXPECT_EQ(self_ext.cooling_rate, 40U);
  EXPECT_EQ(self_ext.maximum_hp, 600U);
  EXPECT_EQ(self_ext.rfid_status, 0x00010203U);
  EXPECT_EQ(self_ext.rfid_status_2, 0x0405U);
  EXPECT_EQ(self_ext.hurt_flags, 0x12U);
  EXPECT_EQ(self_ext.hit_sequence, 7U);
  EXPECT_EQ(self_ext.chassis_power_limit, 100U);
  EXPECT_EQ(ally.valid_flags, 1U);
  EXPECT_FLOAT_EQ(ally.hero_x.value, 1.5F);
  EXPECT_FLOAT_EQ(ally.hero_y.value, 2.5F);
  EXPECT_FLOAT_EQ(ally.engineer_x.value, 3.5F);
  EXPECT_FLOAT_EQ(ally.engineer_y.value, 4.5F);
  EXPECT_FLOAT_EQ(ally.standard_3_x.value, -1.5F);
  EXPECT_FLOAT_EQ(ally.standard_3_y.value, -2.5F);
  EXPECT_FLOAT_EQ(ally.standard_4_x.value, 5.5F);
  EXPECT_FLOAT_EQ(ally.standard_4_y.value, -6.5F);
  EXPECT_EQ(field_event.valid_flags, 0x07U);
  EXPECT_EQ(field_event.event_data, 0x11223344U);
  EXPECT_EQ(field_event.event_data_2, 0x55667788U);
  EXPECT_EQ(field_event.sentry_info, 0x99AABBCCU);
  EXPECT_EQ(field_event.sentry_info_2, 0x1234U);
  EXPECT_EQ(field_event.interaction_cmd_id, 0x0201U);
  EXPECT_EQ(field_event.interaction_sender_id, 7U);
  EXPECT_EQ(field_event.interaction_seq, 42U);
  EXPECT_EQ(field_event.interaction_summary[0], 10U);
  EXPECT_EQ(field_event.interaction_summary[3], 40U);
}

TEST(DecodeFixtures, DecodesAllFourTransmitPacketTypesAndWatchdog) {
  // Given: all frozen v2 transmit slices and the positive-zero watchdog
  // slice.
  const auto bytes = fixtures();

  // When: each transmit slice is decoded using the same explicit schema
  // identity.
  const auto vision = std::get<sentry_hardware_bridge::VisionTarget>(
      decode_fixture(bytes, 211U, 52U));
  const auto twist = std::get<sentry_hardware_bridge::ChassisTwist>(
      decode_fixture(bytes, 263U, 27U));
  const auto rune = std::get<sentry_hardware_bridge::RuneCommand>(
      decode_fixture(bytes, 290U, 24U));
  const auto control = std::get<sentry_hardware_bridge::RobotControl>(
      decode_fixture(bytes, 314U, 16U));
  const auto watchdog = std::get<sentry_hardware_bridge::ChassisTwist>(
      decode_fixture(bytes, 330U, 27U));

  // Then: representative nonzero values and all watchdog values match exactly.
  EXPECT_TRUE(vision.tracking);
  EXPECT_FALSE(vision.allow_fire);
  EXPECT_EQ(vision.id, 6U);
  EXPECT_EQ(vision.armors_num, 4U);
  EXPECT_FLOAT_EQ(vision.x.value, 1.0F);
  EXPECT_FLOAT_EQ(vision.dz2.value, 12.0F);
  EXPECT_FLOAT_EQ(twist.linear_x.value, 1.0F);
  EXPECT_FLOAT_EQ(twist.linear_y.value, -2.0F);
  EXPECT_FLOAT_EQ(twist.angular_z.value, -6.0F);
  EXPECT_FLOAT_EQ(rune.yaw.value, 1.25F);
  EXPECT_FLOAT_EQ(rune.distance.value, 5.5F);
  EXPECT_TRUE(rune.fire_advice);
  EXPECT_EQ(control.gimbal_mode,
            sentry_hardware_bridge::kGimbalModeSectorScan);
  EXPECT_EQ(control.chassis_spin_mode,
            sentry_hardware_bridge::kChassisSpinModeConstant);
  EXPECT_FLOAT_EQ(control.chassis_spin_velocity.value, 2.5F);
  EXPECT_FLOAT_EQ(control.gaze_yaw_world.value, -1.25F);
  EXPECT_FLOAT_EQ(control.sector_half_span.value, 0.75F);
  EXPECT_FLOAT_EQ(watchdog.linear_x.value, 0.0F);
  EXPECT_FALSE(std::signbit(watchdog.linear_x.value));
  EXPECT_FLOAT_EQ(watchdog.linear_y.value, 0.0F);
  EXPECT_FLOAT_EQ(watchdog.linear_z.value, 0.0F);
  EXPECT_FLOAT_EQ(watchdog.angular_x.value, 0.0F);
  EXPECT_FLOAT_EQ(watchdog.angular_y.value, 0.0F);
  EXPECT_FLOAT_EQ(watchdog.angular_z.value, 0.0F);
}

} // namespace
