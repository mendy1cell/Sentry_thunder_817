// Rune Solver ROS2 Node
// Adapted from FYT2024_vision rune_solver_node

#ifndef RUNE_SOLVER_RUNE_SOLVER_NODE_HPP_
#define RUNE_SOLVER_RUNE_SOLVER_NODE_HPP_

#include <algorithm>
#include <deque>
#include <string>
#include <tuple>
#include <vector>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <image_transport/image_transport.hpp>
#include <image_transport/publisher.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <opencv2/opencv.hpp>

#include "auto_aim_interfaces/msg/debug_rune_angle.hpp"
#include "auto_aim_interfaces/msg/gimbal_cmd.hpp"
#include "auto_aim_interfaces/msg/rune_target.hpp"
#include "rune_solver/rune_solver.hpp"

namespace rm_rune {
class RuneSolverNode : public rclcpp::Node {
public:
  RuneSolverNode(const rclcpp::NodeOptions &options);

private:
  void runeTargetCallback(
      const auto_aim_interfaces::msg::RuneTarget::SharedPtr rune_target_msg);

  void setModeCallback(
      const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
      std::shared_ptr<std_srvs::srv::SetBool::Response> response);

  // Rune solver
  std::unique_ptr<RuneSolver> rune_solver_;
  double predict_offset_;

  // Tf message
  std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf2_listener_;

  // Target Subscriber
  rclcpp::Subscription<auto_aim_interfaces::msg::RuneTarget>::SharedPtr
      rune_target_sub_;
  auto_aim_interfaces::msg::RuneTarget last_rune_target_;

  // Predict Target publisher
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr target_pub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::GimbalCmd>::SharedPtr gimbal_pub_;
  rclcpp::TimerBase::SharedPtr pub_timer_;
  void timerCallback();

  // Enable/Disable Rune Solver
  bool enable_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr set_mode_srv_;

  // Dynamic Parameter
  rcl_interfaces::msg::SetParametersResult
  onSetParameters(std::vector<rclcpp::Parameter> parameters);
  rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr
      on_set_parameters_callback_handle_;

  // Camera info part
  std::shared_ptr<sensor_msgs::msg::CameraInfo> cam_info_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub_;

  // Debug info
  bool debug_;
  rclcpp::Publisher<auto_aim_interfaces::msg::DebugRuneAngle>::SharedPtr
      observed_angle_pub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::DebugRuneAngle>::SharedPtr
      predicted_angle_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr fitter_text_pub_;
  visualization_msgs::msg::Marker obs_pos_marker_;
  visualization_msgs::msg::Marker r_tag_pos_marker_;
  visualization_msgs::msg::Marker pred_pos_marker_;
  visualization_msgs::msg::Marker aimming_line_marker_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      marker_pub_;
};
} // namespace rm_rune
#endif
