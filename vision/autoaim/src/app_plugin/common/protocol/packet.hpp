// 冻结串口协议 —— 字节级原样移植，禁止修改任何字段序/位域/尺寸/校验和语义。
// 字节级来源: /home/ben/VSG/reference/rm_vision_ws/src/rm_serial_driver/include/rm_serial_driver/packet.hpp
// （仅去掉 ROS 头依赖；static_assert 尺寸断言在保留原值基础上补齐全部 9 包）
//
// 【0xA5 协议权威更替 #2】2026-10 起，0xA5 SendPacketVision 的权威由
// thunder_sentry_new401（48B，11 维 float）切换为真实 MCU 方言 thunder_sentry_new404：
//   /home/ben/VSG/reference/thunder_sentry_new530/thunder_sentry_new404/application/usb_task.h
//   ReceivedPacketVision_s（52B，12 维 float，含 dz2）。
//   MCU 按 sizeof=52 做 CRC 校验（usb_task.c usb_receive_vision）——48B 帧全部被拒；
//   MCU 弹道解算真实消费 dz2（auto_control.c GimbalControlInit(dz, dz2, ...)）。
// 其余 8 包（0x5A/0x5E/0x5B/0x5C/0x5D/0xA4/0xA6/0xA3）仍冻结原值，勿动。
// 详见 docs/PROTOCOL_404_ALIGNMENT.md（取代 401 版）。
//
// 【0xA5 双方言】byte1 位域按部署车种在两个 MCU 方言间切换（开关键 =
// config/switches.json 的 "dialect"，见 switch_cfg::Dialect；其余 50 字节
// ——header + 12 float + CRC16——两方言完全相同）：
//   sentry    （thunder_sentry_new404 usb_task.h ReceivedPacketVision_s）:
//             tracking(bit0) | allow_fire(bit1) | id(bits2-4) | armors_num(bits5-7)
//             → SendPacketVision（下方，字节级冻结回归锚点，禁改）
//   warehouse （thunde_warehouse_2025 gimbal/Task/Usart_task.h
//             ReceivedPacketVision_s）:
//             tracking(bit0) | id(bits1-3) | armors_num(bits4-6) | bit7 恒 0
//             → SendPacketVisionWarehouse（下方）；无 allow_fire 位——PC 不发
//             火控决策，发火逻辑在 MCU 侧（allow_fire 输入在编码时丢弃）。
//             【52B 待对齐】warehouse 车 MCU 固件需同步扩 ReceivedPacketVision_s
//             到 52B（含 dz2）后方可上车——否则该车型 0xA5 因尺寸/CRC 错位全部
//             拒收（上位机侧 2026-10 已先行扩展，MCU 侧由电控同步）。
#ifndef FRAME_PROTOCOL_PACKET_HPP_
#define FRAME_PROTOCOL_PACKET_HPP_

#include <algorithm>
#include <cstdint>
#include <vector>

namespace frame_protocol {

struct ReceivePacketVision {
  uint8_t header = 0x5A;
  uint8_t detect_color : 1; // 0-red 1-blue
  bool reset_tracker : 1;
  bool rune_enable : 1;     // 0-off 1-on（MCU 告知上位机进入打符模式；new404
                            // auto_control.c 由 rune_enable_flag 写入，其
                            // SetRuneEnable 现无调用者 → 线上恒 0）
  // bit3-5：手动选靶（操作手按键，MCU 每次按键把对应位保持 >=50ms 后清零；
  // 上位机取上升沿，且仅在 switches.json target_select.enable=1 时生效）
  bool select_relock : 1;   // bit3 重锁准星（图像中心）附近目标
  bool select_left : 1;     // bit4 切到当前目标左侧的目标
  bool select_right : 1;    // bit5 切到当前目标右侧的目标
  uint8_t reserved : 2;
  float roll;
  float pitch;
  float yaw;
  float aim_x;
  float aim_y;
  float aim_z;
  uint16_t checksum = 0;
} __attribute__((packed));
static_assert(sizeof(ReceivePacketVision) == 28, "ReceivePacketVision size changed");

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
static_assert(sizeof(ReceivePacketGimbalState) == 24, "ReceivePacketGimbalState size changed");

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

// 0xA5 warehouse 方言（thunde_warehouse_2025 gimbal/Task/Usart_task.h
// ReceivedPacketVision_s）：byte1 = tracking(bit0) | id(bits1-3) |
// armors_num(bits4-6) | reserved(bit7 恒 0)；无 allow_fire 位（发火决策在
// MCU 侧）。12 个 float 字段序与 CRC16 语义与 sentry 方言完全相同。
// 【52B 待对齐】dz2 已随 sentry 方言一并上线（2026-10）；warehouse 车 MCU
// 固件扩 ReceivedPacketVision_s 到 52B 前不得部署该方言上车。
struct SendPacketVisionWarehouse {
  uint8_t header = 0xA5;
  bool tracking : 1;
  uint8_t id : 3;         // 0-outpost 6-guard 7-base
  uint8_t armors_num : 3; // 2-balance 3-outpost 4-normal
  uint8_t reserved : 1;   // 恒 0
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
static_assert(sizeof(SendPacketVisionWarehouse) == 52, "SendPacketVisionWarehouse size changed");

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
static_assert(sizeof(SendPacketTwist) == 27, "SendPacketTwist size changed");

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
static_assert(sizeof(SendPacketRune) == 24, "SendPacketRune size changed");

struct SendPacketRobotControl {
  uint8_t header = 0xA3;
  bool stop_gimbal_scan;
  float chassis_spin_vel;
  uint16_t checksum = 0;
} __attribute__((packed));
static_assert(sizeof(SendPacketRobotControl) == 8, "SendPacketRobotControl size changed");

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
static_assert(sizeof(ReceivePacketAllRobotHP) == 35, "ReceivePacketAllRobotHP size changed");

struct ReceivePacketGameStatus {
  uint8_t header = 0x5C;
  uint8_t game_progress;
  uint16_t stage_remain_time;
  uint16_t checksum = 0;
} __attribute__((packed));
static_assert(sizeof(ReceivePacketGameStatus) == 6, "ReceivePacketGameStatus size changed");

struct ReceivePacketRobotStatus {
  uint8_t header = 0x5D;
  uint8_t robot_id;
  uint16_t current_hp;
  uint16_t shooter_heat;
  bool team_color;
  bool is_attacked;
  uint16_t checksum = 0;
} __attribute__((packed));
static_assert(sizeof(ReceivePacketRobotStatus) == 10, "ReceivePacketRobotStatus size changed");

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

} // namespace frame_protocol

#endif // FRAME_PROTOCOL_PACKET_HPP_
