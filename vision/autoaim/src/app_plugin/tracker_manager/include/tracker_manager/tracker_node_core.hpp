#pragma once
// ============================================================================
// tracker_node_core — ROS-free port of the armor_tracker node logic.
//
// Source (behavior parity, ZERO math change):
//   /home/ben/VSG/reference/rm_vision_ws/src/rm_auto_aim/armor_tracker/src/tracker_node.cpp
//   ArmorTrackerNode constructor (filter models, Q/R, params) +
//   armorsCallback (armor pre-filter, dt handling, per-type lost threshold,
//   state machine drive, TEMP_LOST adaptive prediction, target fill) +
//   /tracker/reset service (state -> LOST).
//
// Deviations from the source (mechanics only, approved by the migration plan):
//   - tf2 camera->odom transform replaced by the ecs_data snapshot chain
//     (built upstream in armor_solver.hpp); armors arrive ALREADY in odom.
//   - rclcpp Time -> timetool::Timestamp (same clock base as the camera
//     InputFrame / serial ECSData timestamps, G10).
//   - dt_ <= 0 guard (clamp to 1e-6): ROS MessageFilter guaranteed strictly
//     increasing stamps; the snapshot strategy can see duplicate/out-of-order
//     stamps, and an int(inf) cast would be UB (fuzz scenario "时间倒流/乱序帧
//     不致崩溃"). Does not alter behavior for monotonic frame streams.
// ============================================================================

#include <memory>
#include <optional>
#include <string>

#include <glog/logging.h>

#include "armor_tracker/tracker.hpp"
#include "time/time.hpp"
#include "type/ControlSignal.hpp"

namespace tracker_manager
{

// Parameters consumed by the node core (declared in tracker_node.cpp).
// Defaults are the rm_vision declare_parameter fallbacks; production values
// come from config/plugins/TrackerManager.json (node_params.yaml armor_tracker
// block, item by item).
struct TrackerNodeParams
{
    // Maximum allowable armor distance in the XOY plane
    double max_armor_distance = 10.0;
    // Maximum allowable armor normal pitch angle (reject horizontal plates)
    double max_armor_pitch = 0.6;

    // Filter selection
    std::string filter_type = "ekf";
    double ukf_alpha = 1e-3;
    double ukf_beta = 2.0;
    double ukf_kappa = 0.0;

    // EKF/UKF process noise
    double s2qxyz = 20.0;
    double s2qyaw = 100.0;
    double s2qr = 1.0;

    // Measurement noise (delta_angle scaling)
    double r_xyz_factor = 0.05;
    double r_yaw = 0.02;
    double r_xy_delta_scale = 0.45;
    double r_z_delta_scale = 0.8;
    double r_yaw_delta_scale = 0.15;

    // Tracker
    double max_match_distance = 0.15;
    double max_match_yaw_diff = 1.0;
    double dz_lpf_alpha = 0.2;
    double dz_max_step = 0.012;
    int tracking_thres = 5;
    double lost_time_thres = 0.3;
    double lost_time_thres_outpost = 0.5;
    double lost_time_thres_balance = 0.4;
    double max_prediction_duration = 0.3;
    double max_dt = 1.0;

    // NIS watchdog
    int nis_window_size = 50;
    double nis_threshold = 9.49;
    double nis_failure_rate_threshold = 0.4;
    int nis_cooldown_after_jump = 5;

    // 手动选靶（0x5A bit3-5）。enable 来自 switches.json modules.target_select.enable
    // （哨兵置 0）；其余来自 TrackerManager.json target_select 块。
    bool target_select_enable = false;
    // 选中后目标丢失多久仍只接受同编号重捕（秒）
    double target_select_lock_timeout = 1.5;
    // 按键命令在找不到候选时最多挂起多久（秒）
    double target_select_pending_timeout = 0.2;
};

// 手动选靶命令
enum class SelectCommand
{
    None,
    Relock,  // 重锁图像中心最近的目标（任意编号）
    Left,    // 当前目标（或准星方向）左侧最近的其他编号目标
    Right,   // 同上，右侧
};

// 以"当前跟踪装甲板"为基准重排 12 维状态，供下游（0xA5 / MCU 选板）使用。
// 跟踪器内部按固定 pair 存 r1/r2/dz（pair0: r1,za；pair1: r2,za+dz；前哨站
// pair k: za+off[k]，off={0,dz,dz2}），而 MCU 约定"yaw 方向那块 = r1、高度 z，
// 相邻板 = r2、z+dz（4 板）/ 第 i 块 z+{0,dz,dz2}[i]（3 板）"。
//   4 板 pair1: r1<->r2 互换，z = za+dz，dz = -dz
//   3 板 pair k: z = za+off[k]，dz = off[k+1]-off[k]，dz2 = off[k+2]-off[k]
// 其余情况原样返回。
[[nodiscard]] Eigen::VectorXd toCurrentArmorBasis(const Eigen::VectorXd & state,
                                                  rm_auto_aim::ArmorsNum armors_num,
                                                  int armor_pair);

// 在 armors 中按方位角挑选 ref_azimuth 左侧（left=true，逆时针为正）或右侧
// 最近的一块装甲板；exclude_id 非空时跳过该编号。找不到返回 -1。
[[nodiscard]] int pickSideArmor(const rm_auto_aim::Armors & armors, double ref_azimuth,
                                bool left, const std::string & exclude_id);

// One frame's publishable target state (auto_aim_interfaces Target.msg fill
// parity, tracking/id/armors_num + the raw 12D state at publish time).
struct TargetSnapshot
{
    bool tracking = false;
    std::string id;
    int armors_num = 0;
    Eigen::VectorXd state = Eigen::VectorXd::Zero(12);
};

class TrackerNodeCore
{
public:
    using Armors = rm_auto_aim::Armors;
    using Tracker = rm_auto_aim::Tracker;

    explicit TrackerNodeCore(const TrackerNodeParams & params);

    // /tracker/reset service parity: state -> LOST (nothing else is touched).
    void reset();

    // ControlSignal (0x5A bits) application — reset_tracker bit, plus the
    // manual target-select bits (rising edge, gated by target_select_enable).
    void apply_control(const ControlSignal & signal);

    // Queue a manual select command directly (tests / non-0x5A sources).
    // Ignored when target_select_enable is false.
    void request_select(SelectCommand cmd);

    // One armorsCallback. `armors` must already be in the odom frame
    // (PnP + odom->camera chain done by the plugin via armor_solver).
    // view_azimuth: gimbal yaw in odom (ecs yaw); left/right selection uses it
    // as the reference direction when no target is being tracked.
    TargetSnapshot process(const Armors & armors, std::optional<double> view_azimuth = std::nullopt);

    [[nodiscard]] const Tracker & tracker() const { return *tracker_; }
    // Manual-select id lock ("" = none).
    [[nodiscard]] const std::string & locked_id() const { return locked_id_; }
    [[nodiscard]] SelectCommand pending_select() const { return pending_cmd_; }

private:
    // Executes a pending manual select on this frame's armors. Returns true when
    // the tracker was re-initialised (the caller then ends the frame like init).
    bool apply_pending_select(const Armors & armors, const timetool::Timestamp & time,
                              std::optional<double> view_azimuth);
    // Id lock bookkeeping on LOST frames (expiry after lock_timeout).
    void update_id_lock(const timetool::Timestamp & time);

    TrackerNodeParams p_;
    std::unique_ptr<Tracker> tracker_;

    // Manual target select state
    bool prev_relock_ = false;
    bool prev_left_ = false;
    bool prev_right_ = false;
    SelectCommand pending_cmd_ = SelectCommand::None;
    std::optional<timetool::Timestamp> pending_since_;
    std::string locked_id_;
    std::optional<timetool::Timestamp> lock_lost_since_;

    // The time when the last message was received
    timetool::Timestamp last_time_{};
    double dt_ = 0.0;
    bool is_first_frame_ = true;
    // Accumulated elapsed time spent continuously in TEMP_LOST (seconds).
    // Replaces lost_count_ * instantaneous dt_ so frame-time jitter cannot
    // cause tracking=true/false flicker or premature TEMP_LOST -> LOST drops.
    double temp_lost_elapsed_ = 0.0;
};

}  // namespace tracker_manager
