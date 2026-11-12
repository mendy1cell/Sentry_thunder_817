#pragma once

// 下位机自瞄控制逻辑的 C++ 移植: auto_control.c 的 AutoAimConsole + JudgeFireFlag。
//
// 移植源: /home/ben/VSG/reference/thunder_sentry_new530/thunder_sentry_new404/application/
//         auto_control.c / auto_control.h
//
// MCU 每个控制周期拿"最近一包 0xA5 + 当前云台角"，输出云台目标角和开火标志。
// 仿真里由 SimCommandTx 以固定周期调用 step()，输入输出用仿真/PC 的角度约定
// （yaw 世界绝对角左正，pitch 下为正），MCU 内部陀螺仪 pitch 上为正的取反关系
// 已在这里吸收: MCU 的 |-aim.pitch - gyro.pitch| 在本约定下就是 |aim.pitch - pitch|。
//
// 与 MCU 的有意差异（都只影响边界情况）:
//   * 开火判断的 yaw 误差做了 ±pi 回绕（MCU 没做，目标在 ±180 度附近会误判）；
//   * 时间用传入的 now_s（仿真/墙钟秒），不读 HAL_GetTick；
//   * 后视引导模式不改写选板记忆（MCU 会改 aim_traj，影响下一帧代价函数）。

#include <optional>

#include "solve_trajectory.hpp"

namespace sim_plugin::mcu
{

// 0xA5 的控制相关字段（ReceivedPacketVision_s）。
struct VisionPacket
{
    bool tracking = false;
    bool allow_fire = false;
    TargetState target;
};

// 云台实际姿态（仿真约定）。
struct GimbalFeedback
{
    double yaw = 0.0;
    double pitch = 0.0; // 向下为正
};

struct AutoAimConfig
{
    SolverConfig solver;
    float max_aim_error_pitch = 0.03f;  // MAX_AIM_ERROR_PITCH rad
    float max_aim_error_yaw = 0.08f;    // MAX_AIM_ERROR_YAW rad
    float max_fire_face_angle = 0.44f;  // MAX_FIRE_FACE_ANGLE rad（约 25 度）
    double fire_continue_s = 0.100;     // FIRE_CONTINUE_TIME
    double rear_guide_hold_timeout_s = 0.700; // REAR_GUIDE_HOLD_TIMEOUT_MS
    float rear_guide_hold_done_th = 0.05f;    // REAR_GUIDE_HOLD_DONE_TH rad
};

struct AutoAimCommand
{
    double yaw = 0.0;   // 云台目标 yaw（世界绝对角）
    double pitch = 0.0; // 云台目标 pitch（向下为正）
    bool fire = false;  // 开火许可（含 100 ms 保持）
    bool tracking = false;    // MCU track_flag
    bool rear_guide = false;  // 处于后视引导（只转 yaw，不解算、不开火）
    std::optional<AimSolution> solution; // 本周期有弹道解算时给出，便于记录/调试
};

class AutoAim
{
public:
    explicit AutoAim(AutoAimConfig config = {}) : config_(config), solver_(config.solver) {}

    const AutoAimConfig &config() const { return config_; }
    // 运行期更新配置（例如把仿真的弹速、重力同步进来），不清空跨帧记忆。
    void setConfig(const AutoAimConfig &config);
    void reset();

    // packet: 最近一包 0xA5；nullopt 表示 USB 断流/超时（MCU 的 toe_is_error 分支，保持当前位置）。
    // now_s: 单调递增的秒。
    AutoAimCommand step(const std::optional<VisionPacket> &packet, const GimbalFeedback &gimbal,
                        double now_s);

private:
    AutoAimConfig config_;
    TrajectorySolver solver_;

    bool rear_guide_hold_active_ = false;
    double rear_guide_hold_yaw_ = 0.0;
    double rear_guide_hold_start_s_ = 0.0;
    std::optional<double> last_fire_ok_s_; // MCU: start_fire_time
};

// yaw_format: 归一化到 [-pi, pi]
double wrapAngle(double angle);

} // namespace sim_plugin::mcu
