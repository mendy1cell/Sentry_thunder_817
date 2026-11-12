#pragma once
// fire_control/power_rune_cmd.hpp — get_rune_data → FireResult::RuneCmd 映射（T4）。
//
// 纯函数（header-only），供 PlannerControl power_rune 分支与 T5 单测共用。
// 权威 = 计划"串联拓扑与全局约定 → rune_cmd 映射表"（逐字段，不得自由发挥）：
//
//   (a) 防护：send.is_find_buff==0 或 !isfinite(send.yaw) 或 !isfinite(send.pitch)
//       → rune_cmd 全零 + fire_advice=false + distance=-1.0
//       （NaN 防护对齐上游 RunePlannerControl.cpp:104-114 拒绝语义；RuneSendData
//        .yaw/pitch 为 float，收敛前可为 NaN，try/catch 接不住）。
//   (b) 否则：
//       yaw        = wrapAngle(send.yaw) * 180/π     —— 同号初始映射（工程默认而非
//                                                     推导结论；台架三点验证后若方向
//                                                     反则整体取负并在 T7 钉死）。
//       pitch      = send.pitch * 180/π
//       yaw_diff   = cmd.yaw − ecs.yaw(deg)
//       pitch_diff = cmd.pitch − (−ecs.pitch)(deg)   —— current_pitch 取负，对齐
//                                                     PlannerControl.cpp:181-182。
//       distance   = −1.0                            —— 哨兵（RuneSendData 无距离；
//                                                     与 MCU 确认 = T7⑤）。
//       fire_advice= send.is_enable_fire && send.is_find_buff &&
//                    (has_ecs ? ecs.is_ready : false) —— is_ready 门对齐上游
//                                                     RunePlannerControl.cpp:92-93。

#include <cmath>

#include "common/math.hpp"
#include "power_rune_interface.hpp"
#include "type/FireResult.hpp"

namespace fire_control
{

// RuneSendData → RuneCmd（角度制 degrees）。has_ecs=false 时 ecs 为全零缓存
// （PlannerControl.last_ecs_ 缺省构造），yaw_diff/pitch_diff 退化为 cmd.yaw/cmd.pitch。
[[nodiscard]] inline FireResult::RuneCmd
make_power_rune_cmd(const power_rune::RuneSendData &send, const ECSData &ecs, bool has_ecs)
{
    FireResult::RuneCmd cmd{};   // 全零 + fire_advice=false
    cmd.distance = -1.0;         // 哨兵：RuneSendData 无距离输出

    // (a) 防护：未发现缓冲 / 非有限角度 → 拒绝（全零 + fire_advice=false + distance=-1）
    if (send.is_find_buff == 0 || !std::isfinite(send.yaw) || !std::isfinite(send.pitch))
        return cmd;

    // (b) 映射（角度制 degrees）
    cmd.yaw = common::wrapAngle(static_cast<double>(send.yaw)) * 180.0 / M_PI;
    cmd.pitch = static_cast<double>(send.pitch) * 180.0 / M_PI;
    cmd.yaw_diff = cmd.yaw - ecs.yaw * 180.0 / M_PI;
    cmd.pitch_diff = cmd.pitch - (-ecs.pitch) * 180.0 / M_PI;
    cmd.fire_advice = send.is_enable_fire && send.is_find_buff &&
                      (has_ecs ? ecs.is_ready : false);
    return cmd;
}

} // namespace fire_control
