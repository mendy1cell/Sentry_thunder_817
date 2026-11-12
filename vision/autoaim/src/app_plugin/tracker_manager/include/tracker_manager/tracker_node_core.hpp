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
};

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

    // ControlSignal (0x5A bits) application — reset_tracker bit.
    void apply_control(const ControlSignal & signal);

    // One armorsCallback. `armors` must already be in the odom frame
    // (PnP + odom->camera chain done by the plugin via armor_solver).
    TargetSnapshot process(const Armors & armors);

    [[nodiscard]] const Tracker & tracker() const { return *tracker_; }

private:
    TrackerNodeParams p_;
    std::unique_ptr<Tracker> tracker_;

    // The time when the last message was received
    timetool::Timestamp last_time_{};
    double dt_ = 0.0;
    bool is_first_frame_ = true;
};

}  // namespace tracker_manager
