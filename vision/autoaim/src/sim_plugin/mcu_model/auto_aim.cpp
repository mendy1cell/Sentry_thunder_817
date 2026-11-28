#include "auto_aim.hpp"

#include <cmath>

namespace sim_plugin::mcu
{

double wrapAngle(double angle)
{
    constexpr double kTwoPi = 2.0 * 3.14159265358979323846;
    angle = std::fmod(angle + 3.14159265358979323846, kTwoPi);
    if (angle < 0.0)
        angle += kTwoPi;
    return angle - 3.14159265358979323846;
}

void AutoAim::setConfig(const AutoAimConfig &config)
{
    config_ = config;
    solver_.setConfig(config.solver);
}

void AutoAim::reset()
{
    solver_.reset();
    rear_guide_hold_active_ = false;
    rear_guide_hold_yaw_ = 0.0;
    rear_guide_hold_start_s_ = 0.0;
    last_fire_ok_s_.reset();
}

AutoAimCommand AutoAim::step(const std::optional<VisionPacket> &packet, const GimbalFeedback &gimbal,
                             double now_s)
{
    AutoAimCommand cmd;

    // UseRearGuideMode: tracking=true 且 allow_fire=false 时，yaw 字段是要转到的全局绝对角
    // （后视相机只负责切位引导），不是装甲板法向角。
    const bool rear_guide_frame = packet && packet->tracking && !packet->allow_fire;

    if (rear_guide_frame)
    {
        rear_guide_hold_active_ = true;
        rear_guide_hold_yaw_ = wrapAngle(packet->target.yaw);
        rear_guide_hold_start_s_ = now_s;
    }
    else if (rear_guide_hold_active_)
    {
        const bool done = std::fabs(wrapAngle(rear_guide_hold_yaw_ - gimbal.yaw)) <=
                          config_.rear_guide_hold_done_th;
        const bool timeout = (now_s - rear_guide_hold_start_s_) > config_.rear_guide_hold_timeout_s;
        const bool front_back = packet && packet->tracking && packet->allow_fire;
        if (done || timeout || front_back)
            rear_guide_hold_active_ = false;
    }

    const bool rear_guide = rear_guide_frame || rear_guide_hold_active_;

    if (rear_guide)
    {
        // 只做大 yaw 切位，不进入装甲板展开和弹道解算。
        cmd.tracking = rear_guide_frame;
        cmd.rear_guide = true;
        cmd.yaw = rear_guide_frame ? wrapAngle(packet->target.yaw) : rear_guide_hold_yaw_;
        cmd.pitch = gimbal.pitch;
        cmd.fire = false;
        solver_.resetSelection(); // MCU: GimbalControlResetSelection()
        return cmd;
    }

    if (packet && packet->tracking)
    {
        cmd.tracking = true;
        const AimSolution solution = solver_.solve(packet->target);
        cmd.yaw = solution.yaw;
        cmd.pitch = solution.pitch;
        cmd.solution = solution;

        // JudgeFireFlag: 允许开火 && 角度误差够小 && 瞄准的装甲板正面朝向我们。
        // 满足后 FIRE_CONTINUE_TIME 内持续保持开火，避免边缘抖动时一断一续。
        const double error_pitch = std::fabs(static_cast<double>(solution.pitch) - gimbal.pitch);
        const double error_yaw = std::fabs(wrapAngle(static_cast<double>(solution.yaw) - gimbal.yaw));
        if (packet->allow_fire && error_pitch < config_.max_aim_error_pitch &&
            error_yaw < config_.max_aim_error_yaw && solution.face_angle < config_.max_fire_face_angle)
        {
            cmd.fire = true;
            last_fire_ok_s_ = now_s;
        }
        else if (last_fire_ok_s_ && (now_s - *last_fire_ok_s_) < config_.fire_continue_s)
        {
            cmd.fire = true;
        }
        return cmd;
    }

    // 丢失目标 / USB 断流: 保持当前位置，不开火。
    cmd.tracking = false;
    cmd.yaw = gimbal.yaw;
    cmd.pitch = gimbal.pitch;
    cmd.fire = false;
    solver_.resetSelection(); // MCU: GimbalControlResetSelection()
    return cmd;
}

} // namespace sim_plugin::mcu
