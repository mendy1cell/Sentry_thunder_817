#pragma once
// =============================================================================
// bridge_protocol.hpp —— 框架 ⇄ ROS 决策层 UDP 桥接线协议（框架侧单一事实来源）
//
// 规格文档: docs/BRIDGE_SPEC.md（T12 定稿，先规格后编码）
// ROS 侧手工镜像: ros_bridge/rm_frame_bridge/include/rm_frame_bridge/
//                 bridge_protocol.hpp（两侧注释互指）
//
// ★ 线格式冻结：帧内每个字节布局固定，禁止任何字节级变更。字节级兼容由
//   tests/bridge_protocol_test.cpp 锁死（本头与镜像头引入同一翻译单元做
//   跨侧编码↔解码逐字节全等比对）。
// ★ 任何结构级改动必须在同一次提交里双侧同步修改（本头 + 镜像头）。
//
// 帧格式: magic "RMBR"(4B) + version(1B) + type(1B) + 定长 payload + CRC16(2B LE)
// CRC16: 反射多项式 0x8408、init 0xFFFF，复用冻结串口协议实现
//        (crc16::Append_CRC16_Check_Sum / Verify_CRC16_Check_Sum)。
//
// 与镜像的**全部刻意差异**（其余——类型/字段名/字段序/字节布局/静态断言——
// 逐项一致；若发现不一致即为漂移，须修回本侧权威）:
//   1. 命名空间: 本侧 bridge_protocol / 镜像 rm_frame_bridge（含 CRC 命名空间
//      本侧 ::crc16 / 镜像 rm_frame_bridge::crc16），使两侧可共存于同一翻译单元。
//   2. 构建隔离: 本侧经框架包含路径引入 protocol/crc.hpp 与
//      type/ChassisCommand.hpp、type/RefereeData.hpp；镜像自包含——quoted 相对
//      引入同目录 crc16.hpp，并内联定义纯 POD 视图 ChassisCommand/RefereeData
//      （框架侧类型含 Eigen/业务头依赖，不得渗入 ROS 构建）。
//   3. CRC 实现形态: 本侧 crc.{hpp,cpp} 声明/定义分离（W_CRC_TABLE 在 cpp）；
//      镜像 header-only vendored crc16.hpp（inline + constexpr 表）。
//
// 纯函数、无 ROS 依赖、无日志依赖 —— 供 DecisionBridge 插件与
// tests/bridge_loopback_test.cpp 共享同一份实现。
// =============================================================================

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <vector>

#include "protocol/crc.hpp"        // 冻结 CRC16（protocol_lib）
#include "type/ChassisCommand.hpp"
#include "type/RefereeData.hpp"

namespace bridge_protocol
{

// ---- 帧头 -------------------------------------------------------------------
inline constexpr std::uint8_t kMagic[4] = {'R', 'M', 'B', 'R'}; // 0x52 0x4D 0x42 0x52
inline constexpr std::uint8_t kVersion = 1;

enum class FrameType : std::uint8_t
{
    ChassisCommand = 1,   // ROS   → 框架（37 B 帧）
    RefereeData = 2,      // 框架  → ROS （50 B 帧）
    SelectedTarget = 3,   // 框架  → ROS （87 B 帧）
};

inline constexpr std::size_t kHeaderSize = 6;   // magic(4) + version(1) + type(1)
inline constexpr std::size_t kCrcSize = 2;

// ---- payload 布局（小端，packed，字段序=规格 §4 表） -------------------------
#pragma pack(push, 1)

struct ChassisCommandPayload           // 29 B，字段序对齐 ChassisCommand.hpp
{
    double linear_x = 0.0;
    double linear_y = 0.0;
    double angular_z = 0.0;
    std::uint8_t stop_gimbal_scan = 0; // 0/1
    float chassis_spin_vel = 0.f;
};

struct RefereeDataPayload              // 42 B，字段序逐字段对齐 RefereeData.hpp
{
    std::uint16_t robot_hp[16] = {};   // red_1..5,7,outpost,base + blue_1..5,7,outpost,base
    std::uint8_t game_progress = 0;
    std::uint16_t stage_remain_time = 0;
    std::uint8_t robot_id = 0;
    std::uint16_t current_hp = 0;
    std::uint16_t shooter_heat = 0;
    std::uint8_t team_color = 0;       // 0=红 1=蓝
    std::uint8_t is_attacked = 0;
};

struct SelectedTargetData              // 79 B payload 的 POD 视图（去框架重类型依赖）
{
    // ECSData 摘要
    std::uint8_t enemy_color = 0;       // 0=Red 1=Blue（待检测敌方色；原 my_color，线字节布局不变）
    std::uint8_t is_start = 0;
    std::uint8_t is_ready = 0;
    double yaw = 0.0;
    double pitch = 0.0;
    double roll = 0.0;
    // 选择结果摘要（TrackResult / 0xA5 TargetState 同序；T12 框架侧恒零，见规格 §4）
    std::uint8_t mode = 0;             // AimMode 枚举值
    std::uint8_t tracking = 0;
    std::uint8_t id = 0;               // kTargetIdMap uint8 编码
    std::uint8_t armors_num = 0;
    float state[12] = {};              // x,y,z,yaw,vx,vy,vz,v_yaw,r1,r2,dz,dz2
};

#pragma pack(pop)

static_assert(sizeof(ChassisCommandPayload) == 29, "BRIDGE_SPEC §4 type 1 payload");
static_assert(sizeof(RefereeDataPayload) == 42, "BRIDGE_SPEC §4 type 2 payload");
static_assert(sizeof(SelectedTargetData) == 79, "BRIDGE_SPEC §4 type 3 payload");

inline constexpr std::size_t kChassisCommandFrameSize = kHeaderSize + sizeof(ChassisCommandPayload) + kCrcSize;      // 37
inline constexpr std::size_t kRefereeDataFrameSize = kHeaderSize + sizeof(RefereeDataPayload) + kCrcSize;            // 50
inline constexpr std::size_t kSelectedTargetFrameSize = kHeaderSize + sizeof(SelectedTargetData) + kCrcSize;         // 87
static_assert(kChassisCommandFrameSize == 37 && kRefereeDataFrameSize == 50 && kSelectedTargetFrameSize == 87,
              "BRIDGE_SPEC §4 frame sizes are frozen");

// ---- 校验状态（丢弃分类计数用，规格 §3 校验顺序） ----------------------------
enum class DecodeStatus : std::uint8_t
{
    Ok,
    BadLength,   // <header+crc、!= 该 type 精确帧长、或超接收缓冲（recvfrom 截断）
    BadMagic,
    BadVersion,
    BadType,
    BadCrc,
};

namespace detail
{

// 校验顺序: 长度下界 → magic → version → type → 精确长度 → CRC（规格 §3）。
// expected_type 由调用方给出（RX 方向只接受 type 1，TX 帧结构相同但方向相反）。
inline DecodeStatus classify(const std::uint8_t *data, std::size_t size, FrameType expected_type)
{
    if (data == nullptr || size < kHeaderSize + kCrcSize)
        return DecodeStatus::BadLength;
    if (data[0] != kMagic[0] || data[1] != kMagic[1] || data[2] != kMagic[2] || data[3] != kMagic[3])
        return DecodeStatus::BadMagic;
    if (data[4] != kVersion)
        return DecodeStatus::BadVersion;
    const auto type = static_cast<FrameType>(data[5]);
    if (type != expected_type)
        return DecodeStatus::BadType;

    std::size_t expected_size = 0;
    switch (expected_type)
    {
        case FrameType::ChassisCommand: expected_size = kChassisCommandFrameSize; break;
        case FrameType::RefereeData: expected_size = kRefereeDataFrameSize; break;
        case FrameType::SelectedTarget: expected_size = kSelectedTargetFrameSize; break;
    }
    if (size != expected_size)
        return DecodeStatus::BadLength;
    if (!crc16::Verify_CRC16_Check_Sum(data, static_cast<std::uint32_t>(size)))
        return DecodeStatus::BadCrc;
    return DecodeStatus::Ok;
}

// 组帧: header + packed payload + CRC16（追加 LE，冻结串口协议同款）。
template <typename PayloadT>
std::vector<std::uint8_t> build_frame(FrameType type, const PayloadT &payload)
{
    std::vector<std::uint8_t> frame(kHeaderSize + sizeof(PayloadT) + kCrcSize);
    frame[0] = kMagic[0];
    frame[1] = kMagic[1];
    frame[2] = kMagic[2];
    frame[3] = kMagic[3];
    frame[4] = kVersion;
    frame[5] = static_cast<std::uint8_t>(type);
    std::memcpy(frame.data() + kHeaderSize, &payload, sizeof(PayloadT));
    crc16::Append_CRC16_Check_Sum(frame.data(), static_cast<std::uint32_t>(frame.size()));
    return frame;
}

template <typename PayloadT>
std::optional<PayloadT> parse_frame(const std::uint8_t *data, std::size_t size, FrameType expected_type)
{
    if (classify(data, size, expected_type) != DecodeStatus::Ok)
        return std::nullopt;
    PayloadT payload;
    std::memcpy(&payload, data + kHeaderSize, sizeof(PayloadT));
    return payload;
}

} // namespace detail

// ---- 编解码公共 API ----------------------------------------------------------

// 分类（丢弃计数用）。Ok 时 decode_* 才会成功。
inline DecodeStatus classify_frame(const std::uint8_t *data, std::size_t size, FrameType expected_type)
{
    return detail::classify(data, size, expected_type);
}

// type 1 —— ChassisCommand
inline std::vector<std::uint8_t> encode_chassis_frame(const ChassisCommand &command)
{
    ChassisCommandPayload payload;
    payload.linear_x = command.linear_x;
    payload.linear_y = command.linear_y;
    payload.angular_z = command.angular_z;
    payload.stop_gimbal_scan = command.stop_gimbal_scan ? 1 : 0;
    payload.chassis_spin_vel = command.chassis_spin_vel;
    return detail::build_frame(FrameType::ChassisCommand, payload);
}

inline std::optional<ChassisCommand> decode_chassis_frame(const std::uint8_t *data, std::size_t size)
{
    const auto payload = detail::parse_frame<ChassisCommandPayload>(data, size, FrameType::ChassisCommand);
    if (!payload.has_value())
        return std::nullopt;
    ChassisCommand command;
    command.linear_x = payload->linear_x;
    command.linear_y = payload->linear_y;
    command.angular_z = payload->angular_z;
    command.stop_gimbal_scan = payload->stop_gimbal_scan != 0;
    command.chassis_spin_vel = payload->chassis_spin_vel;
    return command;
}

// type 2 —— RefereeData（字段序逐字段对齐 RefereeData.hpp 声明序）
inline std::vector<std::uint8_t> encode_referee_frame(const RefereeData &referee)
{
    RefereeDataPayload payload;
    payload.robot_hp[0] = referee.red_1_robot_hp;
    payload.robot_hp[1] = referee.red_2_robot_hp;
    payload.robot_hp[2] = referee.red_3_robot_hp;
    payload.robot_hp[3] = referee.red_4_robot_hp;
    payload.robot_hp[4] = referee.red_5_robot_hp;
    payload.robot_hp[5] = referee.red_7_robot_hp;
    payload.robot_hp[6] = referee.red_outpost_hp;
    payload.robot_hp[7] = referee.red_base_hp;
    payload.robot_hp[8] = referee.blue_1_robot_hp;
    payload.robot_hp[9] = referee.blue_2_robot_hp;
    payload.robot_hp[10] = referee.blue_3_robot_hp;
    payload.robot_hp[11] = referee.blue_4_robot_hp;
    payload.robot_hp[12] = referee.blue_5_robot_hp;
    payload.robot_hp[13] = referee.blue_7_robot_hp;
    payload.robot_hp[14] = referee.blue_outpost_hp;
    payload.robot_hp[15] = referee.blue_base_hp;
    payload.game_progress = referee.game_progress;
    payload.stage_remain_time = referee.stage_remain_time;
    payload.robot_id = referee.robot_id;
    payload.current_hp = referee.current_hp;
    payload.shooter_heat = referee.shooter_heat;
    payload.team_color = referee.team_color ? 1 : 0;
    payload.is_attacked = referee.is_attacked ? 1 : 0;
    return detail::build_frame(FrameType::RefereeData, payload);
}

inline std::optional<RefereeData> decode_referee_frame(const std::uint8_t *data, std::size_t size)
{
    const auto payload = detail::parse_frame<RefereeDataPayload>(data, size, FrameType::RefereeData);
    if (!payload.has_value())
        return std::nullopt;
    RefereeData referee;
    referee.red_1_robot_hp = payload->robot_hp[0];
    referee.red_2_robot_hp = payload->robot_hp[1];
    referee.red_3_robot_hp = payload->robot_hp[2];
    referee.red_4_robot_hp = payload->robot_hp[3];
    referee.red_5_robot_hp = payload->robot_hp[4];
    referee.red_7_robot_hp = payload->robot_hp[5];
    referee.red_outpost_hp = payload->robot_hp[6];
    referee.red_base_hp = payload->robot_hp[7];
    referee.blue_1_robot_hp = payload->robot_hp[8];
    referee.blue_2_robot_hp = payload->robot_hp[9];
    referee.blue_3_robot_hp = payload->robot_hp[10];
    referee.blue_4_robot_hp = payload->robot_hp[11];
    referee.blue_5_robot_hp = payload->robot_hp[12];
    referee.blue_7_robot_hp = payload->robot_hp[13];
    referee.blue_outpost_hp = payload->robot_hp[14];
    referee.blue_base_hp = payload->robot_hp[15];
    referee.game_progress = payload->game_progress;
    referee.stage_remain_time = payload->stage_remain_time;
    referee.robot_id = payload->robot_id;
    referee.current_hp = payload->current_hp;
    referee.shooter_heat = payload->shooter_heat;
    referee.team_color = payload->team_color != 0;
    referee.is_attacked = payload->is_attacked != 0;
    return referee;
}

// type 3 —— SelectedTarget（ECSData 摘要 + 选择结果摘要）
inline std::vector<std::uint8_t> encode_selected_target_frame(const SelectedTargetData &target)
{
    // SelectedTargetData 自身即 packed payload 视图
    return detail::build_frame(FrameType::SelectedTarget, target);
}

inline std::optional<SelectedTargetData> decode_selected_target_frame(const std::uint8_t *data, std::size_t size)
{
    return detail::parse_frame<SelectedTargetData>(data, size, FrameType::SelectedTarget);
}

} // namespace bridge_protocol
