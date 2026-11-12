#pragma once
// ============================================================================
// rune_ballistics — PlannerControl rune branch (T11c): ResistanceCompensator
// pitch compensation + gimbal-command assembly -> FireResult.rune_cmd.
//
// Source (behavior parity, ZERO math change):
//   /home/ben/VSG/reference/rm_vision_ws/src/rm_auto_aim/rune_solver/src/rune_solver.cpp
//     solveGimbalCmd (:223-279) — yaw/pitch from the target, ResistanceCompensator
//     iterate pitch, yaw/pitch diff vs current gimbal, distance, fire_advice
//     shooting-window (TARGET_RADIUS=0.308, min window 1.0 deg).
//
// The compensator itself is rune::ResistanceCompensator
// (include/rune/trajectory_compensator.hpp, header-only, frozen values
// bullet_speed=28.0 gravity=9.8 resistance=0.01 iteration_times=30).
//
// MUST NOT (plan T11): 弹道参数 28/9.8/阻力系数 0.01 零改动。
// ============================================================================

#include <Eigen/Dense>
#include <cmath>

#include "common/math.hpp"

#include "rune/trajectory_compensator.hpp"
#include "type/FireResult.hpp"

namespace fire_control
{

struct RuneBallisticsConfig
{
    // 默认值仅作未配置时兜底；生产配置恒覆盖，权威 = TrackerManager.json rune 块。
    double bullet_speed = 28.0;
    double gravity = 9.8;
    double resistance = 0.01;
    int iteration_times = 30;
    double target_radius = 0.308;        // rune_solver.cpp TARGET_RADIUS
    double min_shooting_range_deg = 1.0;
};

// solveGimbalCmd port: target_position (odom) + current gimbal pose -> rune_cmd.
// current_pitch is expected pre-negated by the caller (rm_vision parity:
// solveGimbalCmd reads the gimbal RPY pitch and NEGATES it).
inline FireResult::RuneCmd computeRuneCmd(const Eigen::Vector3d & target_position,
                                          double current_yaw, double current_pitch,
                                          const RuneBallisticsConfig & cfg = {})
{
    rune::ResistanceCompensator compensator;
    compensator.velocity = cfg.bullet_speed;
    compensator.gravity = cfg.gravity;
    compensator.iteration_times = cfg.iteration_times;
    compensator.resistance = cfg.resistance;

    const double yaw = std::atan2(target_position.y(), target_position.x());
    double pitch = std::atan2(target_position.z(), target_position.head(2).norm());

    if (double temp_pitch = pitch; compensator.compensate(target_position, temp_pitch)) {
        pitch = temp_pitch;
    }
    const double distance = target_position.norm();

    const double cmd_pitch = pitch;
    const double cmd_yaw = common::wrapAngle(yaw);

    FireResult::RuneCmd cmd;
    cmd.yaw = cmd_yaw * 180 / M_PI;
    cmd.pitch = cmd_pitch * 180 / M_PI;
    cmd.yaw_diff = (cmd_yaw - current_yaw) * 180 / M_PI;
    cmd.pitch_diff = (cmd_pitch - current_pitch) * 180 / M_PI;
    cmd.distance = distance;

    double shooting_range_yaw = std::abs(std::atan2(cfg.target_radius / 2, distance)) * 180 / M_PI;
    double shooting_range_pitch = std::abs(std::atan2(cfg.target_radius / 2, distance)) * 180 / M_PI;
    shooting_range_yaw = std::max(shooting_range_yaw, cfg.min_shooting_range_deg);
    shooting_range_pitch = std::max(shooting_range_pitch, cfg.min_shooting_range_deg);

    cmd.fire_advice = std::abs(cmd.yaw_diff) < shooting_range_yaw &&
                      std::abs(cmd.pitch_diff) < shooting_range_pitch;
    return cmd;
}

}  // namespace fire_control
