# MCU Field Map

Schema version: `source-schema-thunder-v2`.

This contract freezes the owner-approved deployed source implementation schema. It is not a firmware-binary version and is not captured physical serial traffic. Production remains blocked on Task 3 live device, firmware, and time identity.

## Authority

- Manifest: `docs/hardware/actual-robot-source-manifest.json` (Task 22)
- Authoritative Git commit: `f7997ba6f686869810d1fec0e13cf92ede226f88`
- Owner assertion: sentry_526night (副本) (archived) is the actual deployed car implementation and is equivalent to the authoritative Git tree at f7997ba
- `packet.hpp` SHA-256: `e53e9c4911a03324c6083f4de1173a22995e987c7f8efe476824634c91a953e7`
- `crc.cpp` SHA-256: `5fcf054a699858723cddb9be3848e273378dff9ea69e3fabe7736fba0cde9a8c`
- `rm_serial_driver.cpp` SHA-256: `2983c43412ec519a519c516c129c5f172c12fc616ba2e37d66c9afdc8fff58ff`
- ABI caveat: packed C++ layout and bit ordering were compiler-probed on this host against both byte-identical read-only `packet.hpp` trees; future codecs must use explicit byte operations, never packed-struct reinterpretation.

## Transport And Framing

- Serial: 115200 baud, parity `none`, stop bits `1`, flow control `none`.
- Data bits: `unresolved` (no value is guessed).
- Byte order: `little` integers and IEEE-754 binary32 floats; C++ `bool` occupies one byte.
- CRC16: `crc16_reflected_lookup_0x8408`, init `0xffff`, no final XOR; reflected lookup update over every byte except the final two; checksum low byte then high byte.

## Packet Fields

### vision_state (`rx`, header `0x5a`, 28 bytes)

| Field | Offset | Bits/width | Type | Signed | Endian | Scale | Unit | Validity | Source symbol |
|---|---:|---:|---|---|---|---:|---|---|---|
| `header` | 0 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `1` | allowed=[90] | `rm_serial_driver::ReceivePacketVision.header` |
| `detect_color` | 1 | bits 0..0 | `bitfield` | False | `not_applicable` | 1.0 | `boolean` | allowed=[0, 1] | `rm_serial_driver::ReceivePacketVision.detect_color` |
| `reset_tracker` | 1 | bits 1..1 | `bitfield` | False | `not_applicable` | 1.0 | `boolean` | allowed=[0, 1] | `rm_serial_driver::ReceivePacketVision.reset_tracker` |
| `rune_enable` | 1 | bits 2..2 | `bitfield` | False | `not_applicable` | 1.0 | `boolean` | allowed=[0, 1] | `rm_serial_driver::ReceivePacketVision.rune_enable` |
| `select_relock` | 1 | bits 3..3 | `bitfield` | False | `not_applicable` | 1.0 | `boolean` | allowed=[0, 1] | `sentry_hardware_bridge::VisionState.select_relock` |
| `select_left` | 1 | bits 4..4 | `bitfield` | False | `not_applicable` | 1.0 | `boolean` | allowed=[0, 1] | `sentry_hardware_bridge::VisionState.select_left` |
| `select_right` | 1 | bits 5..5 | `bitfield` | False | `not_applicable` | 1.0 | `boolean` | allowed=[0, 1] | `sentry_hardware_bridge::VisionState.select_right` |
| `reserved` | 1 | bits 6..7 | `bitfield` | False | `not_applicable` | 1.0 | `1` | allowed=[0] | `sentry_hardware_bridge::VisionState.reserved` |
| `roll` | 2 | 4 B | `float32` | True | `little` | 1.0 | `rad` | finite=True | `rm_serial_driver::ReceivePacketVision.roll` |
| `pitch` | 6 | 4 B | `float32` | True | `little` | 1.0 | `rad` | finite=True | `rm_serial_driver::ReceivePacketVision.pitch` |
| `yaw` | 10 | 4 B | `float32` | True | `little` | 1.0 | `rad` | finite=True | `rm_serial_driver::ReceivePacketVision.yaw` |
| `aim_x` | 14 | 4 B | `float32` | True | `little` | 1.0 | `m` | finite=True | `rm_serial_driver::ReceivePacketVision.aim_x` |
| `aim_y` | 18 | 4 B | `float32` | True | `little` | 1.0 | `m` | finite=True | `rm_serial_driver::ReceivePacketVision.aim_y` |
| `aim_z` | 22 | 4 B | `float32` | True | `little` | 1.0 | `m` | finite=True | `rm_serial_driver::ReceivePacketVision.aim_z` |
| `checksum` | 26 | 2 B | `crc16` | False | `little` | 1.0 | `crc16` | min=0, max=65535 | `rm_serial_driver::ReceivePacketVision.checksum` |

### gimbal_state (`rx`, header `0x5e`, 24 bytes)

| Field | Offset | Bits/width | Type | Signed | Endian | Scale | Unit | Validity | Source symbol |
|---|---:|---:|---|---|---|---:|---|---|---|
| `header` | 0 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `1` | allowed=[94] | `rm_serial_driver::ReceivePacketGimbalState.header` |
| `small_yaw_ready` | 1 | bits 0..0 | `bitfield` | False | `not_applicable` | 1.0 | `boolean` | allowed=[0, 1] | `rm_serial_driver::ReceivePacketGimbalState.small_yaw_ready` |
| `reserved` | 1 | bits 1..7 | `bitfield` | False | `not_applicable` | 1.0 | `1` | allowed=[0] | `rm_serial_driver::ReceivePacketGimbalState.reserved` |
| `roll` | 2 | 4 B | `float32` | True | `little` | 1.0 | `rad` | finite=True | `rm_serial_driver::ReceivePacketGimbalState.roll` |
| `pitch` | 6 | 4 B | `float32` | True | `little` | 1.0 | `rad` | finite=True | `rm_serial_driver::ReceivePacketGimbalState.pitch` |
| `small_yaw_abs` | 10 | 4 B | `float32` | True | `little` | 1.0 | `rad` | finite=True | `rm_serial_driver::ReceivePacketGimbalState.small_yaw_abs` |
| `big_yaw_abs` | 14 | 4 B | `float32` | True | `little` | 1.0 | `rad` | finite=True | `rm_serial_driver::ReceivePacketGimbalState.big_yaw_abs` |
| `small_yaw_rel` | 18 | 4 B | `float32` | True | `little` | 1.0 | `rad` | finite=True | `rm_serial_driver::ReceivePacketGimbalState.small_yaw_rel` |
| `checksum` | 22 | 2 B | `crc16` | False | `little` | 1.0 | `crc16` | min=0, max=65535 | `rm_serial_driver::ReceivePacketGimbalState.checksum` |

### all_robot_hp (`rx`, header `0x5b`, 35 bytes)

| Field | Offset | Bits/width | Type | Signed | Endian | Scale | Unit | Validity | Source symbol |
|---|---:|---:|---|---|---|---:|---|---|---|
| `header` | 0 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `1` | allowed=[91] | `rm_serial_driver::ReceivePacketAllRobotHP.header` |
| `red_1_robot_hp` | 1 | 2 B | `uint16` | False | `little` | 1.0 | `hp` | min=0, max=65535 | `rm_serial_driver::ReceivePacketAllRobotHP.red_1_robot_hp` |
| `red_2_robot_hp` | 3 | 2 B | `uint16` | False | `little` | 1.0 | `hp` | min=0, max=65535 | `rm_serial_driver::ReceivePacketAllRobotHP.red_2_robot_hp` |
| `red_3_robot_hp` | 5 | 2 B | `uint16` | False | `little` | 1.0 | `hp` | min=0, max=65535 | `rm_serial_driver::ReceivePacketAllRobotHP.red_3_robot_hp` |
| `red_4_robot_hp` | 7 | 2 B | `uint16` | False | `little` | 1.0 | `hp` | min=0, max=65535 | `rm_serial_driver::ReceivePacketAllRobotHP.red_4_robot_hp` |
| `red_5_robot_hp` | 9 | 2 B | `uint16` | False | `little` | 1.0 | `hp` | min=0, max=65535 | `rm_serial_driver::ReceivePacketAllRobotHP.red_5_robot_hp` |
| `red_7_robot_hp` | 11 | 2 B | `uint16` | False | `little` | 1.0 | `hp` | min=0, max=65535 | `rm_serial_driver::ReceivePacketAllRobotHP.red_7_robot_hp` |
| `red_outpost_hp` | 13 | 2 B | `uint16` | False | `little` | 1.0 | `hp` | min=0, max=65535 | `rm_serial_driver::ReceivePacketAllRobotHP.red_outpost_hp` |
| `red_base_hp` | 15 | 2 B | `uint16` | False | `little` | 1.0 | `hp` | min=0, max=65535 | `rm_serial_driver::ReceivePacketAllRobotHP.red_base_hp` |
| `blue_1_robot_hp` | 17 | 2 B | `uint16` | False | `little` | 1.0 | `hp` | min=0, max=65535 | `rm_serial_driver::ReceivePacketAllRobotHP.blue_1_robot_hp` |
| `blue_2_robot_hp` | 19 | 2 B | `uint16` | False | `little` | 1.0 | `hp` | min=0, max=65535 | `rm_serial_driver::ReceivePacketAllRobotHP.blue_2_robot_hp` |
| `blue_3_robot_hp` | 21 | 2 B | `uint16` | False | `little` | 1.0 | `hp` | min=0, max=65535 | `rm_serial_driver::ReceivePacketAllRobotHP.blue_3_robot_hp` |
| `blue_4_robot_hp` | 23 | 2 B | `uint16` | False | `little` | 1.0 | `hp` | min=0, max=65535 | `rm_serial_driver::ReceivePacketAllRobotHP.blue_4_robot_hp` |
| `blue_5_robot_hp` | 25 | 2 B | `uint16` | False | `little` | 1.0 | `hp` | min=0, max=65535 | `rm_serial_driver::ReceivePacketAllRobotHP.blue_5_robot_hp` |
| `blue_7_robot_hp` | 27 | 2 B | `uint16` | False | `little` | 1.0 | `hp` | min=0, max=65535 | `rm_serial_driver::ReceivePacketAllRobotHP.blue_7_robot_hp` |
| `blue_outpost_hp` | 29 | 2 B | `uint16` | False | `little` | 1.0 | `hp` | min=0, max=65535 | `rm_serial_driver::ReceivePacketAllRobotHP.blue_outpost_hp` |
| `blue_base_hp` | 31 | 2 B | `uint16` | False | `little` | 1.0 | `hp` | min=0, max=65535 | `rm_serial_driver::ReceivePacketAllRobotHP.blue_base_hp` |
| `checksum` | 33 | 2 B | `crc16` | False | `little` | 1.0 | `crc16` | min=0, max=65535 | `rm_serial_driver::ReceivePacketAllRobotHP.checksum` |

> RM2027 note: wire layout is unchanged, and enemy per-robot HP fields are populated as `0` by the MCU (only outpost/base and ally HP are active).

### game_status (`rx`, header `0x5c`, 6 bytes)

| Field | Offset | Bits/width | Type | Signed | Endian | Scale | Unit | Validity | Source symbol |
|---|---:|---:|---|---|---|---:|---|---|---|
| `header` | 0 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `1` | allowed=[92] | `rm_serial_driver::ReceivePacketGameStatus.header` |
| `game_progress` | 1 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `enum` | min=0, max=255 | `rm_serial_driver::ReceivePacketGameStatus.game_progress` |
| `stage_remain_time` | 2 | 2 B | `uint16` | False | `little` | 1.0 | `s` | min=0, max=65535 | `rm_serial_driver::ReceivePacketGameStatus.stage_remain_time` |
| `checksum` | 4 | 2 B | `crc16` | False | `little` | 1.0 | `crc16` | min=0, max=65535 | `rm_serial_driver::ReceivePacketGameStatus.checksum` |

### robot_status (`rx`, header `0x5d`, 10 bytes)

| Field | Offset | Bits/width | Type | Signed | Endian | Scale | Unit | Validity | Source symbol |
|---|---:|---:|---|---|---|---:|---|---|---|
| `header` | 0 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `1` | allowed=[93] | `rm_serial_driver::ReceivePacketRobotStatus.header` |
| `robot_id` | 1 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `id` | min=0, max=255 | `rm_serial_driver::ReceivePacketRobotStatus.robot_id` |
| `current_hp` | 2 | 2 B | `uint16` | False | `little` | 1.0 | `hp` | min=0, max=65535 | `rm_serial_driver::ReceivePacketRobotStatus.current_hp` |
| `shooter_heat` | 4 | 2 B | `uint16` | False | `little` | 1.0 | `heat_unit` | min=0, max=65535 | `rm_serial_driver::ReceivePacketRobotStatus.shooter_heat` |
| `team_color` | 6 | 1 B | `bool` | False | `not_applicable` | 1.0 | `boolean` | allowed=[0, 1] | `rm_serial_driver::ReceivePacketRobotStatus.team_color` |
| `is_attacked` | 7 | 1 B | `bool` | False | `not_applicable` | 1.0 | `boolean` | allowed=[0, 1] | `rm_serial_driver::ReceivePacketRobotStatus.is_attacked` |
| `checksum` | 8 | 2 B | `crc16` | False | `little` | 1.0 | `crc16` | min=0, max=65535 | `rm_serial_driver::ReceivePacketRobotStatus.checksum` |

### chassis_odom (`rx`, header `0x5f`, 19 bytes)

| Field | Offset | Bits/width | Type | Signed | Endian | Scale | Unit | Validity | Source symbol |
|---|---:|---:|---|---|---|---:|---|---|---|
| `header` | 0 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `1` | allowed=[95] | `sentry_hardware_bridge::ChassisOdom.header` |
| `status_flags` | 1 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `bitmask` | min=0, max=255 | `sentry_hardware_bridge::ChassisOdom.status_flags` |
| `motor_offline_mask` | 2 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `bitmask` | min=0, max=255 | `sentry_hardware_bridge::ChassisOdom.motor_offline_mask` |
| `power_scale_u8` | 3 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `1` | min=0, max=255 | `sentry_hardware_bridge::ChassisOdom.power_scale_u8` |
| `power_pred_w` | 4 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `W` | min=0, max=255 | `sentry_hardware_bridge::ChassisOdom.power_pred_w` |
| `linear_x` | 5 | 4 B | `float32` | True | `little` | 1.0 | `m/s` | finite=True | `sentry_hardware_bridge::ChassisOdom.linear_x` |
| `linear_y` | 9 | 4 B | `float32` | True | `little` | 1.0 | `m/s` | finite=True | `sentry_hardware_bridge::ChassisOdom.linear_y` |
| `angular_z` | 13 | 4 B | `float32` | True | `little` | 1.0 | `rad/s` | finite=True | `sentry_hardware_bridge::ChassisOdom.angular_z` |
| `checksum` | 17 | 2 B | `crc16` | False | `little` | 1.0 | `crc16` | min=0, max=65535 | `sentry_hardware_bridge::ChassisOdom.checksum` |

### referee_self_ext (`rx`, header `0x60`, 25 bytes)

| Field | Offset | Bits/width | Type | Signed | Endian | Scale | Unit | Validity | Source symbol |
|---|---:|---:|---|---|---|---:|---|---|---|
| `header` | 0 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `1` | allowed=[96] | `sentry_hardware_bridge::RefereeSelfExt.header` |
| `valid_flags` | 1 | bits 0..3 | `bitfield` | False | `not_applicable` | 1.0 | `bitmask` | min=0, max=15 | `sentry_hardware_bridge::RefereeSelfExt.valid_flags` |
| `reserved` | 1 | bits 4..7 | `bitfield` | False | `not_applicable` | 1.0 | `1` | allowed=[0] | `sentry_hardware_bridge::RefereeSelfExt.reserved` |
| `bullet_17mm` | 2 | 2 B | `uint16` | False | `little` | 1.0 | `1` | min=0, max=65535 | `sentry_hardware_bridge::RefereeSelfExt.bullet_17mm` |
| `remaining_gold_coin` | 4 | 2 B | `uint16` | False | `little` | 1.0 | `coin` | min=0, max=65535 | `sentry_hardware_bridge::RefereeSelfExt.remaining_gold_coin` |
| `heat_limit` | 6 | 2 B | `uint16` | False | `little` | 1.0 | `heat_unit` | min=0, max=65535 | `sentry_hardware_bridge::RefereeSelfExt.heat_limit` |
| `cooling_rate` | 8 | 2 B | `uint16` | False | `little` | 1.0 | `heat_unit/s` | min=0, max=65535 | `sentry_hardware_bridge::RefereeSelfExt.cooling_rate` |
| `maximum_hp` | 10 | 2 B | `uint16` | False | `little` | 1.0 | `hp` | min=0, max=65535 | `sentry_hardware_bridge::RefereeSelfExt.maximum_hp` |
| `rfid_status` | 12 | 4 B | `uint32` | False | `little` | 1.0 | `bitmask` | min=0, max=4294967295 | `sentry_hardware_bridge::RefereeSelfExt.rfid_status` |
| `rfid_status_2` | 16 | 2 B | `uint16` | False | `little` | 1.0 | `bitmask` | min=0, max=65535 | `sentry_hardware_bridge::RefereeSelfExt.rfid_status_2` |
| `hurt_armor_id` | 18 | bits 0..3 | `bitfield` | False | `not_applicable` | 1.0 | `id` | min=0, max=15 | `sentry_hardware_bridge::RefereeSelfExt.hurt_armor_id` |
| `hurt_type` | 18 | bits 4..7 | `bitfield` | False | `not_applicable` | 1.0 | `enum` | min=0, max=15 | `sentry_hardware_bridge::RefereeSelfExt.hurt_type` |
| `hit_sequence` | 19 | 2 B | `uint16` | False | `little` | 1.0 | `1` | min=0, max=65535 | `sentry_hardware_bridge::RefereeSelfExt.hit_sequence` |
| `chassis_power_limit` | 21 | 2 B | `uint16` | False | `little` | 1.0 | `W` | min=0, max=65535 | `sentry_hardware_bridge::RefereeSelfExt.chassis_power_limit` |
| `checksum` | 23 | 2 B | `crc16` | False | `little` | 1.0 | `crc16` | min=0, max=65535 | `sentry_hardware_bridge::RefereeSelfExt.checksum` |

### ally_position (`rx`, header `0x61`, 36 bytes)

| Field | Offset | Bits/width | Type | Signed | Endian | Scale | Unit | Validity | Source symbol |
|---|---:|---:|---|---|---|---:|---|---|---|
| `header` | 0 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `1` | allowed=[97] | `sentry_hardware_bridge::AllyPosition.header` |
| `valid_flags` | 1 | bits 0..0 | `bitfield` | False | `not_applicable` | 1.0 | `boolean` | allowed=[0, 1] | `sentry_hardware_bridge::AllyPosition.valid_flags` |
| `reserved` | 1 | bits 1..7 | `bitfield` | False | `not_applicable` | 1.0 | `1` | allowed=[0] | `sentry_hardware_bridge::AllyPosition.reserved` |
| `hero_x` | 2 | 4 B | `float32` | True | `little` | 1.0 | `m` | finite=True | `sentry_hardware_bridge::AllyPosition.hero_x` |
| `hero_y` | 6 | 4 B | `float32` | True | `little` | 1.0 | `m` | finite=True | `sentry_hardware_bridge::AllyPosition.hero_y` |
| `engineer_x` | 10 | 4 B | `float32` | True | `little` | 1.0 | `m` | finite=True | `sentry_hardware_bridge::AllyPosition.engineer_x` |
| `engineer_y` | 14 | 4 B | `float32` | True | `little` | 1.0 | `m` | finite=True | `sentry_hardware_bridge::AllyPosition.engineer_y` |
| `standard_3_x` | 18 | 4 B | `float32` | True | `little` | 1.0 | `m` | finite=True | `sentry_hardware_bridge::AllyPosition.standard_3_x` |
| `standard_3_y` | 22 | 4 B | `float32` | True | `little` | 1.0 | `m` | finite=True | `sentry_hardware_bridge::AllyPosition.standard_3_y` |
| `standard_4_x` | 26 | 4 B | `float32` | True | `little` | 1.0 | `m` | finite=True | `sentry_hardware_bridge::AllyPosition.standard_4_x` |
| `standard_4_y` | 30 | 4 B | `float32` | True | `little` | 1.0 | `m` | finite=True | `sentry_hardware_bridge::AllyPosition.standard_4_y` |
| `checksum` | 34 | 2 B | `crc16` | False | `little` | 1.0 | `crc16` | min=0, max=65535 | `sentry_hardware_bridge::AllyPosition.checksum` |

### field_event (`rx`, header `0x62`, 28 bytes)

| Field | Offset | Bits/width | Type | Signed | Endian | Scale | Unit | Validity | Source symbol |
|---|---:|---:|---|---|---|---:|---|---|---|
| `header` | 0 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `1` | allowed=[98] | `sentry_hardware_bridge::FieldEvent.header` |
| `valid_flags` | 1 | bits 0..2 | `bitfield` | False | `not_applicable` | 1.0 | `bitmask` | min=0, max=7 | `sentry_hardware_bridge::FieldEvent.valid_flags` |
| `reserved` | 1 | bits 3..7 | `bitfield` | False | `not_applicable` | 1.0 | `1` | allowed=[0] | `sentry_hardware_bridge::FieldEvent.reserved` |
| `event_data` | 2 | 4 B | `uint32` | False | `little` | 1.0 | `bitmask` | min=0, max=4294967295 | `sentry_hardware_bridge::FieldEvent.event_data` |
| `event_data_2` | 6 | 4 B | `uint32` | False | `little` | 1.0 | `bitmask` | min=0, max=4294967295 | `sentry_hardware_bridge::FieldEvent.event_data_2` |
| `sentry_info` | 10 | 4 B | `uint32` | False | `little` | 1.0 | `bitmask` | min=0, max=4294967295 | `sentry_hardware_bridge::FieldEvent.sentry_info` |
| `sentry_info_2` | 14 | 2 B | `uint16` | False | `little` | 1.0 | `bitmask` | min=0, max=65535 | `sentry_hardware_bridge::FieldEvent.sentry_info_2` |
| `interaction_cmd_id` | 16 | 2 B | `uint16` | False | `little` | 1.0 | `id` | min=0, max=65535 | `sentry_hardware_bridge::FieldEvent.interaction_cmd_id` |
| `interaction_sender_id` | 18 | 2 B | `uint16` | False | `little` | 1.0 | `id` | min=0, max=65535 | `sentry_hardware_bridge::FieldEvent.interaction_sender_id` |
| `interaction_seq` | 20 | 2 B | `uint16` | False | `little` | 1.0 | `1` | min=0, max=65535 | `sentry_hardware_bridge::FieldEvent.interaction_seq` |
| `interaction_summary_0` | 22 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `1` | min=0, max=255 | `sentry_hardware_bridge::FieldEvent.interaction_summary_0` |
| `interaction_summary_1` | 23 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `1` | min=0, max=255 | `sentry_hardware_bridge::FieldEvent.interaction_summary_1` |
| `interaction_summary_2` | 24 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `1` | min=0, max=255 | `sentry_hardware_bridge::FieldEvent.interaction_summary_2` |
| `interaction_summary_3` | 25 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `1` | min=0, max=255 | `sentry_hardware_bridge::FieldEvent.interaction_summary_3` |
| `checksum` | 26 | 2 B | `crc16` | False | `little` | 1.0 | `crc16` | min=0, max=65535 | `sentry_hardware_bridge::FieldEvent.checksum` |

### vision_target (`tx`, header `0xa5`, 52 bytes)

| Field | Offset | Bits/width | Type | Signed | Endian | Scale | Unit | Validity | Source symbol |
|---|---:|---:|---|---|---|---:|---|---|---|
| `header` | 0 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `1` | allowed=[165] | `rm_serial_driver::SendPacketVision.header` |
| `tracking` | 1 | bits 0..0 | `bitfield` | False | `not_applicable` | 1.0 | `boolean` | allowed=[0, 1] | `rm_serial_driver::SendPacketVision.tracking` |
| `allow_fire` | 1 | bits 1..1 | `bitfield` | False | `not_applicable` | 1.0 | `boolean` | allowed=[0, 1] | `rm_serial_driver::SendPacketVision.allow_fire` |
| `id` | 1 | bits 2..4 | `bitfield` | False | `not_applicable` | 1.0 | `1` | min=0, max=7 | `rm_serial_driver::SendPacketVision.id` |
| `armors_num` | 1 | bits 5..7 | `bitfield` | False | `not_applicable` | 1.0 | `1` | min=0, max=7 | `rm_serial_driver::SendPacketVision.armors_num` |
| `x` | 2 | 4 B | `float32` | True | `little` | 1.0 | `m` | finite=True | `rm_serial_driver::SendPacketVision.x` |
| `y` | 6 | 4 B | `float32` | True | `little` | 1.0 | `m` | finite=True | `rm_serial_driver::SendPacketVision.y` |
| `z` | 10 | 4 B | `float32` | True | `little` | 1.0 | `m` | finite=True | `rm_serial_driver::SendPacketVision.z` |
| `yaw` | 14 | 4 B | `float32` | True | `little` | 1.0 | `rad` | finite=True | `rm_serial_driver::SendPacketVision.yaw` |
| `vx` | 18 | 4 B | `float32` | True | `little` | 1.0 | `m/s` | finite=True | `rm_serial_driver::SendPacketVision.vx` |
| `vy` | 22 | 4 B | `float32` | True | `little` | 1.0 | `m/s` | finite=True | `rm_serial_driver::SendPacketVision.vy` |
| `vz` | 26 | 4 B | `float32` | True | `little` | 1.0 | `m/s` | finite=True | `rm_serial_driver::SendPacketVision.vz` |
| `v_yaw` | 30 | 4 B | `float32` | True | `little` | 1.0 | `rad/s` | finite=True | `rm_serial_driver::SendPacketVision.v_yaw` |
| `r1` | 34 | 4 B | `float32` | True | `little` | 1.0 | `m` | finite=True | `rm_serial_driver::SendPacketVision.r1` |
| `r2` | 38 | 4 B | `float32` | True | `little` | 1.0 | `m` | finite=True | `rm_serial_driver::SendPacketVision.r2` |
| `dz` | 42 | 4 B | `float32` | True | `little` | 1.0 | `m` | finite=True | `rm_serial_driver::SendPacketVision.dz` |
| `dz2` | 46 | 4 B | `float32` | True | `little` | 1.0 | `m` | finite=True | `rm_serial_driver::SendPacketVision.dz2` |
| `checksum` | 50 | 2 B | `crc16` | False | `little` | 1.0 | `crc16` | min=0, max=65535 | `rm_serial_driver::SendPacketVision.checksum` |

### chassis_twist (`tx`, header `0xa4`, 27 bytes)

| Field | Offset | Bits/width | Type | Signed | Endian | Scale | Unit | Validity | Source symbol |
|---|---:|---:|---|---|---|---:|---|---|---|
| `header` | 0 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `1` | allowed=[164] | `rm_serial_driver::SendPacketTwist.header` |
| `linear_x` | 1 | 4 B | `float32` | True | `little` | 1.0 | `m/s` | finite=True | `rm_serial_driver::SendPacketTwist.linear_x` |
| `linear_y` | 5 | 4 B | `float32` | True | `little` | 1.0 | `m/s` | finite=True | `rm_serial_driver::SendPacketTwist.linear_y` |
| `linear_z` | 9 | 4 B | `float32` | True | `little` | 1.0 | `m/s` | finite=True | `rm_serial_driver::SendPacketTwist.linear_z` |
| `angular_x` | 13 | 4 B | `float32` | True | `little` | 1.0 | `rad/s` | finite=True | `rm_serial_driver::SendPacketTwist.angular_x` |
| `angular_y` | 17 | 4 B | `float32` | True | `little` | 1.0 | `rad/s` | finite=True | `rm_serial_driver::SendPacketTwist.angular_y` |
| `angular_z` | 21 | 4 B | `float32` | True | `little` | 1.0 | `rad/s` | finite=True | `rm_serial_driver::SendPacketTwist.angular_z` |
| `checksum` | 25 | 2 B | `crc16` | False | `little` | 1.0 | `crc16` | min=0, max=65535 | `rm_serial_driver::SendPacketTwist.checksum` |

### rune_command (`tx`, header `0xa6`, 24 bytes)

| Field | Offset | Bits/width | Type | Signed | Endian | Scale | Unit | Validity | Source symbol |
|---|---:|---:|---|---|---|---:|---|---|---|
| `header` | 0 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `1` | allowed=[166] | `rm_serial_driver::SendPacketRune.header` |
| `yaw` | 1 | 4 B | `float32` | True | `little` | 1.0 | `rad` | finite=True | `rm_serial_driver::SendPacketRune.yaw` |
| `pitch` | 5 | 4 B | `float32` | True | `little` | 1.0 | `rad` | finite=True | `rm_serial_driver::SendPacketRune.pitch` |
| `yaw_diff` | 9 | 4 B | `float32` | True | `little` | 1.0 | `rad` | finite=True | `rm_serial_driver::SendPacketRune.yaw_diff` |
| `pitch_diff` | 13 | 4 B | `float32` | True | `little` | 1.0 | `rad` | finite=True | `rm_serial_driver::SendPacketRune.pitch_diff` |
| `distance` | 17 | 4 B | `float32` | True | `little` | 1.0 | `m` | finite=True | `rm_serial_driver::SendPacketRune.distance` |
| `fire_advice` | 21 | 1 B | `bool` | False | `not_applicable` | 1.0 | `boolean` | allowed=[0, 1] | `rm_serial_driver::SendPacketRune.fire_advice` |
| `checksum` | 22 | 2 B | `crc16` | False | `little` | 1.0 | `crc16` | min=0, max=65535 | `rm_serial_driver::SendPacketRune.checksum` |

### robot_control (`tx`, header `0xa3`, 16 bytes)

| Field | Offset | Bits/width | Type | Signed | Endian | Scale | Unit | Validity | Source symbol |
|---|---:|---:|---|---|---|---:|---|---|---|
| `header` | 0 | 1 B | `uint8` | False | `not_applicable` | 1.0 | `1` | allowed=[163] | `sentry_hardware_bridge::RobotControl.header` |
| `gimbal_mode` | 1 | bits 0..1 | `bitfield` | False | `not_applicable` | 1.0 | `enum` | allowed=[0, 1, 2] | `sentry_hardware_bridge::RobotControl.gimbal_mode` |
| `chassis_spin_mode` | 1 | bits 2..2 | `bitfield` | False | `not_applicable` | 1.0 | `enum` | allowed=[0, 1] | `sentry_hardware_bridge::RobotControl.chassis_spin_mode` |
| `reserved` | 1 | bits 3..7 | `bitfield` | False | `not_applicable` | 1.0 | `1` | allowed=[0] | `sentry_hardware_bridge::RobotControl.reserved` |
| `chassis_spin_vel` | 2 | 4 B | `float32` | True | `little` | 1.0 | `rad/s` | finite=True | `sentry_hardware_bridge::RobotControl.chassis_spin_vel` |
| `gaze_yaw_world` | 6 | 4 B | `float32` | True | `little` | 1.0 | `rad` | finite=True | `sentry_hardware_bridge::RobotControl.gaze_yaw_world` |
| `sector_half_span` | 10 | 4 B | `float32` | True | `little` | 1.0 | `rad` | min=0, max=3.1415927410125732, finite=True | `sentry_hardware_bridge::RobotControl.sector_half_span` |
| `checksum` | 14 | 2 B | `crc16` | False | `little` | 1.0 | `crc16` | min=0, max=65535 | `sentry_hardware_bridge::RobotControl.checksum` |

## HERO Mapping

| Destination | Status | Source | Dependency / reason |
|---|---|---|---|
| `Refree.competition_type` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.competition_stage` | `unsupported` | `game_status.game_progress` | enum semantics are not proved identical |
| `Refree.stage_time` | `supported` | `game_status.stage_remain_time` | none |
| `Refree.dart_target` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.small_energy_state` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.big_energy_state` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.friend_hero` | `supported` | `all_robot_hp.{red_1_robot_hp|blue_1_robot_hp}` | robot_status.team_color must be known |
| `Refree.friend_engineer` | `supported` | `all_robot_hp.{red_2_robot_hp|blue_2_robot_hp}` | robot_status.team_color must be known |
| `Refree.friend_infantry3` | `supported` | `all_robot_hp.{red_3_robot_hp|blue_3_robot_hp}` | robot_status.team_color must be known |
| `Refree.friend_infantry4` | `supported` | `all_robot_hp.{red_4_robot_hp|blue_4_robot_hp}` | robot_status.team_color must be known |
| `Refree.friend_sentry` | `supported` | `all_robot_hp.{red_7_robot_hp|blue_7_robot_hp}` | robot_status.team_color must be known |
| `Refree.friend_outpost` | `supported` | `all_robot_hp.{red_outpost_hp|blue_outpost_hp}` | robot_status.team_color must be known |
| `Refree.friend_base` | `supported` | `all_robot_hp.{red_base_hp|blue_base_hp}` | robot_status.team_color must be known |
| `Refree.enemy_outpost_hp` | `supported` | `all_robot_hp.{blue_outpost_hp|red_outpost_hp}` | robot_status.team_color must be known |
| `Refree.enemy_base_hp` | `supported` | `all_robot_hp.{blue_base_hp|red_base_hp}` | robot_status.team_color must be known |
| `Refree.status_supply_non_overlap` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.status_supply_overlap` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.status_supply_occupied` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.energy_activation` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.highland_status` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.trapezoid_status` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.dart_hit_time` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.center_control` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.robot_id` | `supported` | `robot_status.robot_id` | none |
| `Refree.robot_level` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.current_hp` | `supported` | `robot_status.current_hp` | none |
| `Refree.max_hp` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.cooling_rate` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.heat_limit` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.chassis_heat_limit` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.position_x` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.position_y` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.orientation` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.bullet_17mm` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.bullet_42mm` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.remaining_gold` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.projectile_allowance_fortress` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.hero_x` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.hero_y` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.engineer_x` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.engineer_y` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.infantry3_x` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.infantry3_y` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.infantry4_x` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.infantry4_y` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.sentry_bullet_allowance` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.sentry_remote_bullet_count` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.sentry_remote_hp_count` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.sentry_confirm_revive` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.sentry_immediate_revive` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.sentry_revive_cost` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.energy_mechanism_available` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.additional_status_bit0` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.additional_status_bits1_11` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Refree.additional_status_bits12_15` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Radar.robot_1_position` | `unsupported` | `none` | unsupported_by_source_protocol |
| `Tovision.control_mode` | `unsupported` | `none` | legacy decision field is not semantically equivalent to vision_target or robot_control |
| `Tovision.sight_mode` | `unsupported` | `none` | legacy decision field is not semantically equivalent to vision_target or robot_control |
| `Tovision.hit_priority` | `unsupported` | `none` | legacy decision field is not semantically equivalent to vision_target or robot_control |
| `Tovision.dishit` | `unsupported` | `none` | legacy decision field is not semantically equivalent to vision_target or robot_control |
| `Tovision.expect_spin_degree` | `unsupported` | `none` | legacy decision field is not semantically equivalent to vision_target or robot_control |
| `Tovision.is_arrived` | `unsupported` | `none` | legacy decision field is not semantically equivalent to vision_target or robot_control |

### Unsupported Capabilities

- `trigger_point`: `unsupported_by_source_protocol`; leave_unavailable_and_emit_diagnostic.

### Normalized Chassis Command

- `/control/chassis_cmd_vel.linear_x` -> `chassis_twist.linear_x`: exact; Task 7/8 enforce bounds and watchdog.
- `/control/chassis_cmd_vel.linear_y` -> `chassis_twist.linear_y`: exact; Task 7/8 enforce bounds and watchdog.
- `/control/chassis_cmd_vel.linear_z` -> `chassis_twist.linear_z`: exact; Task 7/8 enforce bounds and watchdog.
- `/control/chassis_cmd_vel.angular_x` -> `chassis_twist.angular_x`: exact; Task 7/8 enforce bounds and watchdog.
- `/control/chassis_cmd_vel.angular_y` -> `chassis_twist.angular_y`: exact; Task 7/8 enforce bounds and watchdog.
- `/control/chassis_cmd_vel.angular_z` -> `chassis_twist.angular_z`: exact; Task 7/8 enforce bounds and watchdog.

Unsupported fields are not published and remain unavailable; emit the recorded diagnostic reason. Never zero/default an unsupported field and never publish a partially misleading `Refree` message before all dependencies for its mapped subset, including team color for conditional HP, are known.
