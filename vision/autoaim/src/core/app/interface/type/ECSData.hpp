#pragma once
#include "time/time.hpp"

enum class MyColor
{
    Red,
    Blue
};

enum class AimMode
{
    AutoAim = 1,
    SmallRune,
    BigRune,
    OutPost,
    StaticOutPost,
    BaseTop,
    BaseBottom
};

struct ECSData
{
    MyColor enemy_color = MyColor::Red; // 待检测敌方色（0x5A detect_color；0x5D 到达后 = 己方 team_color 反色，裁判优先）
    AimMode mode;
    bool is_start;   // 比赛开始标志位
    bool is_ready; // 是否可以打弹
    double yaw;   // 云台当前的yaw
    double pitch; // 云台当前的pitch
    double roll;  // 云台当前的roll
    timetool::Timestamp timestamp; // 收包时刻（与相机 InputFrame 同一时基）
};
