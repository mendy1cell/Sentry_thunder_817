#pragma once

// 冻结协议 RX 包 → 框架结构体映射（纯函数，可单测）。
// 语义权威: .omo/plans/rm-vision-to-autoaim-frame.md “串联拓扑与全局约定” 中的
// 0x5A/0x5C → ECSData 字段映射表（G3）——冻结协议没有 mode/is_start/is_ready 位，
// 按表合成；本文件不得引入任何解析副作用，供 ReceiveDecoder 插件与单测共用。
//
// 冻结协议源: /home/ben/VSG/reference/rm_vision_ws/src/rm_serial_driver/include/rm_serial_driver/packet.hpp
//
// 【0x5A bit2 语义】bit2 = rune_enable（new404 usb_task.h SendPacketVision_s +
// auto_control.c:327 由 rune_enable_flag 写入）。new404 的 SetRuneEnable() 现
// 无调用者 → 线上恒 0 → 真实硬件 mode 恒 AutoAim；MCU 侧接入遥控开关后该位
// 即端到端激活符链路。401 方言的 "fire 反馈" 标注已废弃（MCU 无此位，
// mcu_fire_feedback 字段已删）。详见 docs/PROTOCOL_404_ALIGNMENT.md。

#include <cstdint>
#include <optional>

#include "protocol/packet.hpp"

#include "type/ECSData.hpp"
#include "type/ControlSignal.hpp"
#include "type/GimbalState.hpp"
#include "type/RefereeData.hpp"
#include "time/time.hpp"

namespace receive_decoder
{

// 0x5A detect_color（0=红, 1=蓝）→ MyColor 直接映射。
// 语义 = 待检测敌方颜色（检测器过滤用）；rune 分支直接消费该敌方色
// （cd_my_color 0=红/1=蓝，power_rune 0→RED 直接映射，无再次取反）。
inline MyColor to_enemy_color(std::uint8_t detect_color)
{
    return detect_color == 0 ? MyColor::Red : MyColor::Blue;
}

// 己方色 → 敌方色。RmReceiveDecoder 与 MockReceiveDecoder 共用原语。
inline MyColor opposite(MyColor color)
{
    return color == MyColor::Red ? MyColor::Blue : MyColor::Red;
}

// 敌色合并（裁判优先）：0x5D team_color 已到 → 敌方色 = 己方反色，覆盖 0x5A
// detect_color；未到 → 回退 0x5A 直接映射（现状行为）。
// referee_team_color: 0x5D team_color（0=红 1=蓝，己方色）；nullopt = 尚未收到。
inline MyColor resolve_enemy_color(std::uint8_t detect_color,
                                   std::optional<bool> referee_team_color)
{
    if (referee_team_color.has_value())
        return opposite(*referee_team_color ? MyColor::Blue : MyColor::Red);
    return to_enemy_color(detect_color);
}

// rune_enable → AimMode 初值（映射表: 0→AutoAim, 1→SmallRune；
// 检测出大符后由 rune 链升 BigRune——RuneTarget.is_big_rune 语义）。
// BaseTop/BaseBottom/OutPost 在冻结协议下不可达，保留枚举不使用。
// 真实硬件：0x5A bit2 = rune_enable 接真值（new404 现恒 0 → 恒 AutoAim；
// MCU 接入开关后端到端激活）。
inline AimMode to_aim_mode(bool rune_enable)
{
    return rune_enable ? AimMode::SmallRune : AimMode::AutoAim;
}

// 0x5A → ECSData（映射表逐行实现）：
//   enemy_color ← resolve_enemy_color（0x5D 裁判优先合并：己方反色覆盖 0x5A）
//   mode       ← to_aim_mode(bit2 rune_enable)（new404 现恒 0 → AutoAim；
//                MCU 侧 SetRuneEnable 接入后端到端激活符链路）
//   is_start   恒 true（rm_vision 链路无此门控，行为等价）
//   is_ready   恒 true（发火门控由 PlannerControl 按 allow_fire 逻辑计算）
//   yaw/pitch/roll ← 0x5A 三轴
//   timestamp  ← 收包时刻（与相机 InputFrame 同一时基 timetool::Timestamp）
// referee_team_color: 0x5D team_color（己方色）；nullopt = 尚未收到 0x5D。
inline ECSData to_ecs_data(const frame_protocol::ReceivePacketVision &packet,
                           timetool::Timestamp recv_time,
                           std::optional<bool> referee_team_color)
{
    ECSData data{};
    data.enemy_color = resolve_enemy_color(packet.detect_color, referee_team_color);
    // rune 模式接真值：bit2 rune_enable（new404 现恒 0）→ mode = AutoAim/SmallRune。
    data.mode = to_aim_mode(packet.rune_enable != 0);
    data.is_start = true;
    data.is_ready = true;
    data.yaw = packet.yaw;
    data.pitch = packet.pitch;
    data.roll = packet.roll;
    data.timestamp = recv_time;
    return data;
}

// 0x5A → ControlSignal（承载 bit 信号域）。
// previous_color: 上一帧颜色（nullopt = 首帧）；detect_color_changed 语义对齐
// rm_serial_driver.cpp:293-294 的 `!initial_set_param_ || packet.detect_color != previous_receive_color_`
// （首帧视为 changed；裁判驱动的颜色翻转同样计入 changed）。
// referee_team_color: 0x5D team_color（己方色）；nullopt = 尚未收到 0x5D。
inline ControlSignal to_control_signal(const frame_protocol::ReceivePacketVision &packet,
                                       std::optional<MyColor> previous_color,
                                       std::optional<bool> referee_team_color)
{
    ControlSignal signal{};
    signal.detect_color = resolve_enemy_color(packet.detect_color, referee_team_color);
    signal.detect_color_changed =
        !previous_color.has_value() || *previous_color != signal.detect_color;
    signal.reset_tracker = packet.reset_tracker != 0;
    // bit2 = rune_enable 接真值（new404 现恒 0；MCU 接入开关后端到端激活）。
    signal.rune_enable = packet.rune_enable != 0;
    signal.select_relock = packet.select_relock != 0;
    signal.select_left = packet.select_left != 0;
    signal.select_right = packet.select_right != 0;
    return signal;
}

// 0x5E → GimbalState（24B 镜像，后端盲跟硬门控数据源，
// rm_serial_driver.cpp:566-574, 671-688）
inline GimbalState to_gimbal_state(const frame_protocol::ReceivePacketGimbalState &packet)
{
    GimbalState state{};
    state.small_yaw_ready = packet.small_yaw_ready != 0;
    state.roll = packet.roll;
    state.pitch = packet.pitch;
    state.small_yaw_abs = packet.small_yaw_abs;
    state.big_yaw_abs = packet.big_yaw_abs;
    state.small_yaw_rel = packet.small_yaw_rel;
    return state;
}

// 0x5B/0x5C/0x5D → RefereeData：三种子包字段合并进同一结构。
// RefereeData 是三种裁判包的聚合镜像；每解出一子包就更新对应字段组并发布，
// 未涉及的字段组保持 base 中的既有值（跨包类型保序）。

inline RefereeData apply_robot_hp(RefereeData base,
                                  const frame_protocol::ReceivePacketAllRobotHP &packet)
{
    base.red_1_robot_hp = packet.red_1_robot_hp;
    base.red_2_robot_hp = packet.red_2_robot_hp;
    base.red_3_robot_hp = packet.red_3_robot_hp;
    base.red_4_robot_hp = packet.red_4_robot_hp;
    base.red_5_robot_hp = packet.red_5_robot_hp;
    base.red_7_robot_hp = packet.red_7_robot_hp;
    base.red_outpost_hp = packet.red_outpost_hp;
    base.red_base_hp = packet.red_base_hp;
    base.blue_1_robot_hp = packet.blue_1_robot_hp;
    base.blue_2_robot_hp = packet.blue_2_robot_hp;
    base.blue_3_robot_hp = packet.blue_3_robot_hp;
    base.blue_4_robot_hp = packet.blue_4_robot_hp;
    base.blue_5_robot_hp = packet.blue_5_robot_hp;
    base.blue_7_robot_hp = packet.blue_7_robot_hp;
    base.blue_outpost_hp = packet.blue_outpost_hp;
    base.blue_base_hp = packet.blue_base_hp;
    return base;
}

inline RefereeData apply_game_status(RefereeData base,
                                     const frame_protocol::ReceivePacketGameStatus &packet)
{
    base.game_progress = packet.game_progress;
    base.stage_remain_time = packet.stage_remain_time;
    return base;
}

inline RefereeData apply_robot_status(RefereeData base,
                                      const frame_protocol::ReceivePacketRobotStatus &packet)
{
    base.robot_id = packet.robot_id;
    base.current_hp = packet.current_hp;
    base.shooter_heat = packet.shooter_heat;
    base.team_color = packet.team_color;
    base.is_attacked = packet.is_attacked;
    return base;
}

} // namespace receive_decoder
