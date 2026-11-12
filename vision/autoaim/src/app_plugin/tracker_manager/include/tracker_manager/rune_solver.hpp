#pragma once
// ============================================================================
// rune_solver — ROS-free port of the rm_vision rune tracking core
// (rune_solver.cpp): PnP pose + 4D EKF [x,y,z,yaw] + Ceres curve fitter +
// big/small motion determination + target-position prediction.
//
// Source (behavior parity, ZERO math change):
//   /home/ben/VSG/reference/rm_vision_ws/src/rm_auto_aim/rune_solver/src/rune_solver.cpp
//   + include/rune_solver/{rune_solver.hpp,curve_fitter.hpp,motion_model.hpp,
//     pnp_solver.hpp,types.hpp}
//
// Deviations (mechanics only):
//   - tf2 camera->odom transform replaced by an explicit per-frame
//     Eigen::Matrix4d T_odom_2_camera (the framework builds it from the
//     ecs_data snapshot + static extrinsics, see tracker_manager/armor_solver.hpp).
//   - rclcpp::Time -> double seconds (same epoch base as timetool::Timestamp).
//   - Ballistics (solveGimbalCmd / trajectory_compensator) are NOT ported here —
//     that is PlannerControl's rune branch (T11c); the ResistanceCompensator
//     lives in include/rune/trajectory_compensator.hpp and is consumed there.
//     (rm_vision couples them in one node; the framework splits tracking vs
//     ballistics across the TrackerManager / PlannerControl plugin boundary.)
// ============================================================================

#include <array>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/core.hpp>

#include "tracker_manager/curve_fitter.hpp"
#include "tracker_manager/rune_ekf.hpp"
#include "tracker_manager/rune_pnp.hpp"
#include "tracker_manager/rune_types.hpp"

namespace tracker_manager
{

class RuneSolver
{
public:
    struct Params
    {
        // 默认值仅作未配置时兜底；生产配置恒覆盖，权威 = TrackerManager.json rune 块。
        std::string compensator_type = "resistance";
        double gravity = 9.8;
        double bullet_speed = 28.0;
        double resistance = 0.01;
        double angle_offset_thres = 0.78;
        double lost_time_thres = 0.5;
        bool auto_type_determined = true;
        std::array<double, 4> ekf_q = {4e-4, 1e-4, 1e-4, 1e-4};
        std::array<double, 4> ekf_r = {4e-2, 1e-2, 1e-2, 1e-2};
    };

    // RuneTarget.msg parity: 5 keypoints + is_lost + is_big_rune + stamp.
    // pts order: [r_center, bottom_left, top_left, top_right, bottom_right].
    struct RuneTargetInput
    {
        std::array<cv::Point2f, KEYPOINTS_NUM> pts{};
        bool is_lost = true;
        bool is_big_rune = false;
        double timestamp_sec = 0.0;
    };

    enum State
    {
        LOST,
        DETECTING,
        TRACKING,
    };

    // camera_matrix: 3x3 CV_64F; dist_coeffs: 1xN CV_64F.
    RuneSolver(const Params & params, const cv::Mat & camera_matrix,
               const cv::Mat & dist_coeffs);

    // set_mode disable parity: full reset to LOST.
    void reset();

    double init(const RuneTargetInput & target, const Eigen::Matrix4d & T_odom_2_camera);
    double update(const RuneTargetInput & target, const Eigen::Matrix4d & T_odom_2_camera);
    double predictTarget(Eigen::Vector3d & predicted_position, double timestamp);
    Eigen::Matrix4d solvePose(const RuneTargetInput & target,
                              const Eigen::Matrix4d & T_odom_2_camera);

    Eigen::Vector3d getCenterPosition() const { return ekf_state_.head(3); }
    Eigen::Vector3d getTargetPosition(double angle_diff) const;
    double getCurAngle() const { return last_angle_; }
    Eigen::Vector4d getState() const { return ekf_state_; }
    bool isBig() const { return curve_fitter->getType() == MotionType::BIG; }

    State tracker_state = LOST;
    std::unique_ptr<CurveFitter> curve_fitter;

private:
    double getNormalAngle(const RuneTargetInput & target);
    double getObservedAngle(double normal_angle);
    cv::Point2f getCenterPoint(const std::array<cv::Point2f, ARMOR_KEYPOINTS_NUM> & armor_points) const;
    Eigen::Vector4d getStateFromTransform(const Eigen::Matrix4d & transform) const;

    Params params_;
    std::unique_ptr<RunePnPSolver> pnp_solver_;
    std::unique_ptr<RuneCenterEKF> ekf_;

    double last_observed_angle_ = 0.0;
    double last_angle_ = 0.0;
    double start_time_ = 0.0;
    double last_time_ = 0.0;

    Eigen::Vector4d ekf_state_ = Eigen::Vector4d::Zero();
};

}  // namespace tracker_manager
