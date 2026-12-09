// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
// Modified 2026 Thunder Team

#ifndef SENTRY_HARDWARE_BRIDGE__PACKETS_HPP_
#define SENTRY_HARDWARE_BRIDGE__PACKETS_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <variant>

namespace sentry_hardware_bridge {

inline constexpr std::string_view kSupportedSchemaVersion =
    "source-schema-thunder-v2";
inline constexpr std::size_t kMaximumFrameLength = 52U;

enum class PacketKind : std::uint8_t {
  unknown,
  vision_state,
  gimbal_state,
  all_robot_hp,
  game_status,
  robot_status,
  chassis_odom,
  referee_self_ext,
  ally_position,
  field_event,
  vision_target,
  chassis_twist,
  rune_command,
  robot_control
};

enum class DetectColor : std::uint8_t { red = 0U, blue = 1U };
enum class TeamColor : std::uint8_t { red = 0U, blue = 1U };

struct Meters {
  const float value;
};
struct Radians {
  const float value;
};
struct MetersPerSecond {
  const float value;
};
struct RadiansPerSecond {
  const float value;
};

struct VisionState {
  const DetectColor detect_color;
  const bool reset_tracker;
  const bool rune_enable;
  const bool select_relock;
  const bool select_left;
  const bool select_right;
  const Radians roll;
  const Radians pitch;
  const Radians yaw;
  const Meters aim_x;
  const Meters aim_y;
  const Meters aim_z;
};

struct GimbalState {
  const bool small_yaw_ready;
  const Radians roll;
  const Radians pitch;
  const Radians small_yaw_abs;
  const Radians big_yaw_abs;
  const Radians small_yaw_rel;
};

struct AllRobotHp {
  const std::uint16_t red_1_robot_hp;
  const std::uint16_t red_2_robot_hp;
  const std::uint16_t red_3_robot_hp;
  const std::uint16_t red_4_robot_hp;
  const std::uint16_t red_5_robot_hp;
  const std::uint16_t red_7_robot_hp;
  const std::uint16_t red_outpost_hp;
  const std::uint16_t red_base_hp;
  const std::uint16_t blue_1_robot_hp;
  const std::uint16_t blue_2_robot_hp;
  const std::uint16_t blue_3_robot_hp;
  const std::uint16_t blue_4_robot_hp;
  const std::uint16_t blue_5_robot_hp;
  const std::uint16_t blue_7_robot_hp;
  const std::uint16_t blue_outpost_hp;
  const std::uint16_t blue_base_hp;
};

struct GameStatus {
  const std::uint8_t game_progress;
  const std::uint16_t stage_remain_time_seconds;
};

struct RobotStatus {
  const std::uint8_t robot_id;
  const std::uint16_t current_hp;
  const std::uint16_t shooter_heat;
  const TeamColor team_color;
  const bool is_attacked;
};

struct ChassisOdom {
  const std::uint8_t status_flags;
  const std::uint8_t motor_offline_mask;
  const std::uint8_t power_scale_u8;
  const std::uint8_t power_pred_w;
  const MetersPerSecond linear_x;
  const MetersPerSecond linear_y;
  const RadiansPerSecond angular_z;
};

struct RefereeSelfExt {
  const std::uint8_t valid_flags;
  const std::uint16_t bullet_17mm;
  const std::uint16_t remaining_gold_coin;
  const std::uint16_t heat_limit;
  const std::uint16_t cooling_rate;
  const std::uint16_t maximum_hp;
  const std::uint32_t rfid_status;
  const std::uint16_t rfid_status_2;
  const std::uint8_t hurt_flags;
  const std::uint16_t hit_sequence;
  const std::uint16_t chassis_power_limit;
};

struct AllyPosition {
  const std::uint8_t valid_flags;
  const Meters hero_x;
  const Meters hero_y;
  const Meters engineer_x;
  const Meters engineer_y;
  const Meters standard_3_x;
  const Meters standard_3_y;
  const Meters standard_4_x;
  const Meters standard_4_y;
};

struct FieldEvent {
  const std::uint8_t valid_flags;
  const std::uint32_t event_data;
  const std::uint32_t event_data_2;
  const std::uint32_t sentry_info;
  const std::uint16_t sentry_info_2;
  const std::uint16_t interaction_cmd_id;
  const std::uint16_t interaction_sender_id;
  const std::uint16_t interaction_seq;
  const std::array<std::uint8_t, 4U> interaction_summary;
};

struct VisionTarget {
  const bool tracking;
  const bool allow_fire;
  const std::uint8_t id;
  const std::uint8_t armors_num;
  const Meters x;
  const Meters y;
  const Meters z;
  const Radians yaw;
  const MetersPerSecond vx;
  const MetersPerSecond vy;
  const MetersPerSecond vz;
  const RadiansPerSecond v_yaw;
  const Meters r1;
  const Meters r2;
  const Meters dz;
  const Meters dz2;
};

struct ChassisTwist {
  const MetersPerSecond linear_x;
  const MetersPerSecond linear_y;
  const MetersPerSecond linear_z;
  const RadiansPerSecond angular_x;
  const RadiansPerSecond angular_y;
  const RadiansPerSecond angular_z;
};

struct RuneCommand {
  const Radians yaw;
  const Radians pitch;
  const Radians yaw_diff;
  const Radians pitch_diff;
  const Meters distance;
  const bool fire_advice;
};

// Byte 1 of the 0xA3 frame: bits 0..1 gimbal_mode (0..2; 3 rejected),
// bit 2 chassis_spin_mode (0=sine, 1=constant), bits 3..7 reserved (must be zero).
constexpr std::uint8_t kGimbalModeAutoPatrol = 0U;
constexpr std::uint8_t kGimbalModeSectorScan = 1U;
constexpr std::uint8_t kGimbalModeLockBearing = 2U;
constexpr std::uint8_t kChassisSpinModeSine = 0U;
constexpr std::uint8_t kChassisSpinModeConstant = 1U;
constexpr float kMaxSectorHalfSpanRad = 3.14159274F;

struct RobotControl {
  const std::uint8_t gimbal_mode;
  const RadiansPerSecond chassis_spin_velocity;
  const std::uint8_t chassis_spin_mode;
  const Radians gaze_yaw_world;
  const Radians sector_half_span;
};

using Packet =
    std::variant<VisionState, GimbalState, AllRobotHp, GameStatus, RobotStatus,
                 ChassisOdom, RefereeSelfExt, AllyPosition, FieldEvent,
                 VisionTarget, ChassisTwist, RuneCommand, RobotControl>;

enum class ProtocolErrorCode : std::uint8_t {
  unsupported_version,
  invalid_byte_view,
  empty_frame,
  unknown_header,
  length_mismatch,
  bad_crc,
  invalid_bool,
  reserved_bits_set,
  nonfinite_value,
  out_of_range
};

struct ProtocolError {
  const ProtocolErrorCode code;
  const PacketKind packet_kind;
  const std::uint8_t header;
  const std::string_view field;
  const std::string_view context;
};

using DecodeResult = std::variant<Packet, ProtocolError>;

PacketKind packet_kind(std::uint8_t header) noexcept;
std::size_t packet_length(PacketKind kind) noexcept;
std::uint8_t packet_header(PacketKind kind) noexcept;

} // namespace sentry_hardware_bridge

#endif
