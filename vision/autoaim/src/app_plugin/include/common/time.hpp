#pragma once

// 时间戳 → epoch 秒（double）单一权威（2 处内联 → 1）。
//
// RmTrackerManager 的 toSeconds 与 PlannerControl 的 nowSeconds 都是同一句
// std::chrono::duration<double>(...time_since_epoch()).count() 的手抄副本，
// 收敛到本头。core timetool 仅提供 to_epoch_nanoseconds（uint64），本头保留
// double 秒语义（rune_solver rclcpp::Time seconds parity）。

#include <chrono>

#include "time/time.hpp"

namespace common
{

// 统一时间戳 → epoch 秒（double）。
[[nodiscard]] inline double toEpochSeconds(const timetool::Timestamp & ts)
{
    return std::chrono::duration<double>(ts.time_since_epoch()).count();
}

}  // namespace common
