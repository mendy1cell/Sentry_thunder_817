#pragma once
// ============================================================================
// common/math.hpp — 角度归一化的单一权威（任务 6 收敛 6 站点 → 2 规范形）。
//
// 两种规范形语义在 ±π 边界不同，刻意不强行统一：
//   - wrapAngle（atan2 式）：返回值域 [-pi, pi]。fire_control 两处手抄的规范形。
//   - normalizeAnglePi（while 平移式）：返回值域 [-pi, pi]（边界值与 atan2 式
//     在奇数倍 π 处相差 1 ULP——atan2 经浮点 sin/cos 落到 π 前一个可表示 double，
//     while 式经 3π-2π 精确落到 π）。tracker/UKF 三处的规范形，循环条件
//     （`> M_PI` / `< -M_PI`）与原三处逐字符一致。
// ============================================================================

#include <cmath>

namespace common
{

// 归一化到 [-pi, pi]（atan2 式，fire_control 两处手抄的规范形）
[[nodiscard]] inline double wrapAngle(double a)
{
    return std::atan2(std::sin(a), std::cos(a));
}

// 归一化到 (-pi, pi]（while 平移式，tracker/UKF 三处的规范形——语义边界与
// atan2 式在 -π 处不同，不强行统一）
[[nodiscard]] inline double normalizeAnglePi(double a)
{
    while (a > M_PI)
        a -= 2.0 * M_PI;
    while (a < -M_PI)
        a += 2.0 * M_PI;
    return a;
}

}  // namespace common
