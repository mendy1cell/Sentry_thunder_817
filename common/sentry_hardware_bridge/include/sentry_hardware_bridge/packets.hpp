// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef SENTRY_HARDWARE_BRIDGE__PACKETS_HPP_
#define SENTRY_HARDWARE_BRIDGE__PACKETS_HPP_

#include <cstddef>
#include <cstdint>
#include <string_view>
#include <variant>

namespace sentry_hardware_bridge {

inline constexpr std::string_view kSupportedSchemaVersion =
    "source-schema-e53e9c4911a03324";
inline constexpr std::size_t kMaximumFrameLength = 52U;

enum class PacketKind : std::uint8_t {
  unknown,
  vision_state,
  gimbal_state,
  all_robot_hp,
  game_status,
  robot_status,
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

// Byte 1 of the 0xA3 frame: bit0 stop_gimbal_scan, bit1 chassis_spin_mode,
// bits 2..7 reserved (must be zero).
constexpr std::uint8_t kChassisSpinModeSine = 0U;
constexpr std::uint8_t kChassisSpinModeConstant = 1U;

struct RobotControl {
  const bool stop_gimbal_scan;
  const RadiansPerSecond chassis_spin_velocity;
  const std::uint8_t chassis_spin_mode;
};

using Packet =
    std::variant<VisionState, GimbalState, AllRobotHp, GameStatus, RobotStatus,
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
