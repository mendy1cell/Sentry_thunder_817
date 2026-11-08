#ifndef RM_SERIAL_DRIVER__PACKET_HPP_
#define RM_SERIAL_DRIVER__PACKET_HPP_

#include <algorithm>
#include <cstdint>
#include <vector>

namespace rm_serial_driver {
struct ReceivePacketVision {
  uint8_t header = 0x5A;
  uint8_t detect_color : 1; // 0-red 1-blue
  bool reset_tracker : 1;
  bool rune_enable : 1;     // 0-off 1-on (controlled by MCU)
  uint8_t reserved : 5;
  float roll;
  float pitch;
  float yaw;
  float aim_x;
  float aim_y;
  float aim_z;
  uint16_t checksum = 0;
} __attribute__((packed));

struct ReceivePacketGimbalState {
  uint8_t header = 0x5E;
  bool small_yaw_ready : 1;
  uint8_t reserved : 7;
  float roll;
  float pitch;
  float small_yaw_abs;
  float big_yaw_abs;
  float small_yaw_rel;
  uint16_t checksum = 0;
} __attribute__((packed));

struct SendPacketVision {
  uint8_t header = 0xA5;
  bool tracking : 1;
  bool allow_fire : 1;
  uint8_t id : 3;         // 0-outpost 6-guard 7-base
  uint8_t armors_num : 3; // 2-balance 3-outpost 4-normal
  float x;
  float y;
  float z;
  float yaw;
  float vx;
  float vy;
  float vz;
  float v_yaw;
  float r1;
  float r2;
  float dz;
  float dz2;
  uint16_t checksum = 0;
} __attribute__((packed));

static_assert(sizeof(SendPacketVision) == 52, "SendPacketVision size changed");

struct SendPacketTwist {
  uint8_t header = 0xA4;
  float linear_x;
  float linear_y;
  float linear_z;
  float angular_x;
  float angular_y;
  float angular_z;
  uint16_t checksum = 0;
} __attribute__((packed));

struct SendPacketRune {
  uint8_t header = 0xA6;
  float yaw;
  float pitch;
  float yaw_diff;
  float pitch_diff;
  float distance;
  bool fire_advice;
  uint16_t checksum = 0;
} __attribute__((packed));

// Byte 1 matches the MCU's ReceivedPacketScanStatus_s flags byte:
// bit0 stop_gimbal_scan, bit1 chassis_spin_mode (0 sine, 1 constant).
struct SendPacketRobotControl {
  uint8_t header = 0xA3;
  uint8_t stop_gimbal_scan : 1;  // bit-fields: set explicitly (C++14)
  uint8_t chassis_spin_mode : 1;
  uint8_t reserved : 6;
  float chassis_spin_vel;
  uint16_t checksum = 0;
} __attribute__((packed));

static_assert(sizeof(SendPacketRobotControl) == 8,
              "SendPacketRobotControl size changed");

struct ReceivePacketAllRobotHP {
  uint8_t header = 0x5B;
  uint16_t red_1_robot_hp;
  uint16_t red_2_robot_hp;
  uint16_t red_3_robot_hp;
  uint16_t red_4_robot_hp;
  uint16_t red_5_robot_hp;
  uint16_t red_7_robot_hp;
  uint16_t red_outpost_hp;
  uint16_t red_base_hp;
  uint16_t blue_1_robot_hp;
  uint16_t blue_2_robot_hp;
  uint16_t blue_3_robot_hp;
  uint16_t blue_4_robot_hp;
  uint16_t blue_5_robot_hp;
  uint16_t blue_7_robot_hp;
  uint16_t blue_outpost_hp;
  uint16_t blue_base_hp;
  uint16_t checksum = 0;
} __attribute__((packed));

struct ReceivePacketGameStatus {
  uint8_t header = 0x5C;
  uint8_t game_progress;
  uint16_t stage_remain_time;
  uint16_t checksum = 0;
} __attribute__((packed));

struct ReceivePacketRobotStatus {
  uint8_t header = 0x5D;
  uint8_t robot_id;
  uint16_t current_hp;
  uint16_t shooter_heat;
  bool team_color;
  bool is_attacked;
  uint16_t checksum = 0;
} __attribute__((packed));

template <typename T> inline T fromVector(const std::vector<uint8_t> &data) {
  T packet;
  std::copy(data.begin(), data.end(), reinterpret_cast<uint8_t *>(&packet));
  return packet;
}

template <typename T> inline std::vector<uint8_t> toVector(const T &data) {
  std::vector<uint8_t> packet(sizeof(T));
  std::copy(reinterpret_cast<const uint8_t *>(&data),
            reinterpret_cast<const uint8_t *>(&data) + sizeof(T),
            packet.begin());
  return packet;
}

} // namespace rm_serial_driver

#endif // RM_SERIAL_DRIVER__PACKET_HPP_
