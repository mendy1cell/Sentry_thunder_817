#pragma once

// rune_mode — T11 rune 链的模式门控单一事实来源（G19 行为保全约束）。
//
// 0x5A 映射表（计划"串联拓扑与全局约定"节 / receive_decoder/mapping.hpp
// to_aim_mode）：rune_enable=0 → AutoAim；rune_enable=1 → SmallRune 初值，
// rune 链检测出大符后升 BigRune（RuneTarget.is_big_rune 语义）。BaseTop/
// BaseBottom/OutPost 在冻结协议下不可达。
//
// G19 硬约束：所有 rune 分支必须以 isRuneMode() 为最前置判断——
// mode=AutoAim 时 rune 代码路径零执行（各插件持有执行计数器，单测+
// 日志断言；AutoAim 延迟零影响）。

#include "type/ECSData.hpp"

namespace rune
{

// 仅 SmallRune / BigRune 走 rune 分支；AutoAim 及其余（冻结协议不可达的）
// 枚举值一律走既有装甲路径。
[[nodiscard]] inline bool isRuneMode(AimMode mode)
{
    return mode == AimMode::SmallRune || mode == AimMode::BigRune;
}

}  // namespace rune
