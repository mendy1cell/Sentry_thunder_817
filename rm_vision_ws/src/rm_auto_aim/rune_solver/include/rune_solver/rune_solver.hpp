// Rune Solver - PnP + EKF + motion prediction
// Adapted from FYT2024_vision rune_solver

#ifndef RUNE_SOLVER_RUNE_SOLVER_HPP_
#define RUNE_SOLVER_RUNE_SOLVER_HPP_

#include <algorithm>
#include <array>
#include <deque>
#include <memory>
#include <tuple>
#include <vector>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/time.hpp>

#include "auto_aim_interfaces/msg/gimbal_cmd.hpp"
#include "auto_aim_interfaces/msg/rune_target.hpp"
#include "rune_solver/curve_fitter.hpp"
#include "rune_solver/extended_kalman_filter.hpp"
#include "rune_solver/motion_model.hpp"
#include "rune_solver/pnp_solver.hpp"
#include "rune_solver/trajectory_compensator.hpp"
#include "rune_solver/types.hpp"

namespace rm_rune {

class RuneSolver {
public:
  struct RuneSolverParams {
    std::string compensator_type;
    double gravity;
    double bullet_speed;
    double angle_offset_thres;
    double lost_time_thres;
    bool auto_type_determined;
  };

  enum State {
    LOST,
    DETECTING,
    TRACKING,
  } tracker_state;

  RuneSolver(const RuneSolverParams &sr_params,
             std::shared_ptr<tf2_ros::Buffer> tf2_buffer);

  double
  init(const auto_aim_interfaces::msg::RuneTarget::SharedPtr received_target);
  double
  update(const auto_aim_interfaces::msg::RuneTarget::SharedPtr receive_target);
  double predictTarget(Eigen::Vector3d &predicted_position, double timestamp);
  Eigen::Matrix4d solvePose(const auto_aim_interfaces::msg::RuneTarget &target);
  auto_aim_interfaces::msg::GimbalCmd
  solveGimbalCmd(const Eigen::Vector3d &target);

  Eigen::Vector3d getCenterPosition() const;
  Eigen::Vector3d getTargetPosition(double angle_diff) const;
  double getCurAngle() const;

  // Solvers
  std::unique_ptr<PnPSolver> pnp_solver;
  std::unique_ptr<TrajectoryCompensator> trajectory_compensator;
  std::unique_ptr<CurveFitter> curve_fitter;
  std::unique_ptr<RuneCenterEKF> ekf;

  RuneSolverParams rune_solver_params;

private:
  double getNormalAngle(
      const auto_aim_interfaces::msg::RuneTarget::SharedPtr received_target);
  double getObservedAngle(double normal_angle);
  cv::Point2f getCenterPoint(
      const std::array<cv::Point2f, ARMOR_KEYPOINTS_NUM> &armor_points);
  Eigen::Vector4d getStateFromTransform(const Eigen::Matrix4d &transform) const;

  double last_observed_angle_;
  double last_angle_;
  double start_time_;
  double last_time_;

  Eigen::Vector4d ekf_state_;

  std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
};

} // namespace rm_rune
#endif // RUNE_SOLVER_RUNE_SOLVER_HPP_
