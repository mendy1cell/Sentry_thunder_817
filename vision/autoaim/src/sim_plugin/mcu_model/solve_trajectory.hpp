#pragma once

// 下位机弹道解算的 C++ 移植（纯函数/类，不依赖框架、不依赖仿真）。
//
// 移植源: /home/ben/VSG/reference/thunder_sentry_new530/thunder_sentry_new404/application/
//         solve_trajectory.c / solve_trajectory.h
//
// 目的: 实车上 0xA5 只下发 12 维目标状态，弹道/提前量/选板在 MCU 内完成；
// 仿真没有 MCU，所以把同一份算法搬到 PC 侧，让仿真闭环与实车行为对齐。
//
// 移植纪律: 算法原样保留（float 运算、迭代次数、阈值、代价函数系数一致），
// 仅做三件事:
//   1. 把文件级全局变量 (st / t / last_armor_idx / aim_traj) 收进类成员；
//   2. 把写死的宏常量收进 SolverConfig，便于"实车 vs 仿真"差异化配置；
//   3. 角度约定固定为 PC/仿真可见的约定（见下）。
// MCU 原代码里的可疑之处（如 z 偏移被算出来却未使用）按原样保留并在
// 对应位置以 "MCU 原样" 标注，不在这里"顺手修复"。
//
// 角度约定（与 rm_aim_sim 协议、本仓库 ECSData 一致）:
//   yaw   世界系绝对角 rad，向左为正
//   pitch rad，向下为正（MCU 的 aim_traj.pitch 即此约定）
// 目标位置/速度在 odom 系（原点在云台中心，x 前 y 左 z 上），单位 m, m/s。

#include <cstdint>

namespace sim_plugin::mcu
{

inline constexpr float kPi = 3.1415926535f;

// 0xA5 下发的目标状态（对应 ReceivedPacketVision_s 的目标部分）。
struct TargetState
{
    float x = 0.0f, y = 0.0f, z = 0.0f;
    float vx = 0.0f, vy = 0.0f, vz = 0.0f;
    float yaw = 0.0f;   // 被跟踪装甲板的朝向角（世界系）
    float v_yaw = 0.0f; // 目标整车角速度
    float r1 = 0.0f;    // 目标中心到当前一对装甲板的距离
    float r2 = 0.0f;    // 目标中心到另一对装甲板的距离
    float dz = 0.0f;    // 另一对装甲板相对高度差
    float dz2 = 0.0f;   // 第二对（对面）装甲板相对高度差
    std::uint8_t armors_num = 4; // 2 平衡 / 3 前哨 / 其他按 4 处理
};

// 下位机里写死的宏常量 + 实车标定出的偏置，集中在这里。
// 默认值 = 实车 thunder_sentry_new404（auto_control.h / solve_trajectory.c）。
struct SolverConfig
{
    float v0 = 23.0f;          // V0   弹速 m/s
    float k = 0.038f;          // FRICTION_COEFF 水平方向空气阻力系数；<=1e-5 视为无阻力
    float gravity = 9.80f;     // GRAVITY
    float s_static = 0.11f;    // S_STATIC 枪口前推距离 m
    float z_static = -0.05f;   // Z_STATIC yaw 轴到枪口水平面的垂直距离 m
    int bias_time_ms = 25;     // BIAS_TIME 通信/系统固定延迟 ms
    float yaw_offset = 0.01f;  // 实车标定偏置（solve_trajectory.c yaw_offset）
    float pitch_offset = -0.03f; // 实车标定偏置（solve_trajectory.c pitch_offset）
};

struct AimSolution
{
    float pitch = 0.0f; // 目标 pitch，下为正（含 pitch_offset）
    float yaw = 0.0f;   // 目标 yaw，世界系绝对角（含 yaw_offset）
    float aim_x = 0.0f; // 选中装甲板在命中时刻的位置
    float aim_y = 0.0f;
    float aim_z = 0.0f;
    float face_angle = 0.0f;  // 选中装甲板正面与视线夹角 rad（min_face_angle，开火判断用）
    float flight_time = 0.0f; // 弹丸飞行时间 s
    int armor_index = 0;      // 选中的装甲板序号
};

class TrajectorySolver
{
public:
    explicit TrajectorySolver(SolverConfig config = {}) : config_(config) {}

    const SolverConfig &config() const { return config_; }
    void setConfig(const SolverConfig &config) { config_ = config; }

    // 清空跨帧记忆（上一次瞄准角、上一次选板、飞行时间初值），对应 MCU 重启。
    void reset();
    // MCU GimbalControlResetSelection: 目标丢失/后视引导时清选板记忆
    void resetSelection();

    // GimbalControlInit + GimbalControlTransform。
    // 跨帧状态: 选板代价函数引用上一次的输出角与板号（MCU 里是全局变量）。
    AimSolution solve(const TargetState &target);

    // GimbalControlBulletModel: 水平距离 x 处、仰角 angle(向上为正) 的弹道高度，
    // 同时更新内部飞行时间。
    float bulletHeight(float x, float v, float angle);

    // GimbalControlGetPitch: 返回命中 (x, y) 所需仰角（向上为正）。
    // 注意不是 solve() 输出的 pitch（那个是取负后的下为正）。
    float solvePitch(float x, float y, float v);

private:
    struct ArmorPose
    {
        float x = 0.0f, y = 0.0f, z = 0.0f, yaw = 0.0f;
    };

    int armorCount() const;
    float ballisticHeightTime(float x, float v, float angle, float *flight_time) const;
    float estimateFlightTimeByDistance(float dist, float aim_z, float v) const;
    void armorAtTime(float flight_time, int armor_idx, int armor_count, float bias_time_s,
                     ArmorPose &out) const;
    float solveInterceptTime(int armor_idx, int armor_count, float bias_time_s,
                             ArmorPose &armor_out) const;

    SolverConfig config_;
    TargetState target_{}; // MCU: st.*（每帧 Init 时整体覆盖）

    float t_ = 0.5f;          // MCU: 全局 t，上一次飞行时间，作迭代初值
    // MCU: has_last_sel / last_sel_*（选板记忆，按绝对朝向）
    bool has_last_sel_ = false;
    float last_sel_armor_yaw_ = 0.0f;
    float last_sel_yaw_ = 0.0f;
    float last_sel_pitch_ = 0.0f;
};

} // namespace sim_plugin::mcu
