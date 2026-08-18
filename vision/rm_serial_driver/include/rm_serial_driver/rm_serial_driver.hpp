// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.

#ifndef RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_
#define RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_

#include <tf2_ros/transform_broadcaster.h>

#include <auto_aim_interfaces/msg/gimbal_cmd.hpp>
#include <auto_aim_interfaces/msg/armors.hpp>
#include <auto_aim_interfaces/msg/target.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <rm_decision_interfaces/msg/all_robot_hp.hpp>
#include <rm_decision_interfaces/msg/game_status.hpp>
#include <rm_decision_interfaces/msg/robot_control.hpp>
#include <rm_decision_interfaces/msg/robot_status.hpp>
#include <serial_driver/serial_driver.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <example_interfaces/msg/float32.hpp>
#include <visualization_msgs/msg/marker.hpp>

// C++ system

#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace rm_serial_driver {
class RMSerialDriver : public rclcpp::Node {
public:
  explicit RMSerialDriver(const rclcpp::NodeOptions &options);

  ~RMSerialDriver() override;

private:
  enum class RearHandoffState {
    IDLE,
    ACQUIRING,
    HANDOFF,
  };

  void getParams();

  void receiveDataVision();
  void receiveDataGimbalState(std::vector<uint8_t> header);

  void receiveDataAllRobotHP(std::vector<uint8_t> header);

  void receiveDataGameStatus(std::vector<uint8_t> header);

  void receiveDataRobotStatus(std::vector<uint8_t> header);

  void sendDataVision(auto_aim_interfaces::msg::Target::SharedPtr msg);
  void updateFrontTarget(auto_aim_interfaces::msg::Target::SharedPtr msg);
  void updateRearArmors(auto_aim_interfaces::msg::Armors::SharedPtr msg);
  void publishSelectedTarget();

  void sendDataTwist(geometry_msgs::msg::Twist::SharedPtr msg);

  void
  sendRobotControl(rm_decision_interfaces::msg::RobotControl::SharedPtr msg);

  void sendCmdSpin(example_interfaces::msg::Float32::SharedPtr msg);

  void sendDataRune(auto_aim_interfaces::msg::GimbalCmd::SharedPtr msg);

  void reopenPort();

  void setParam(const rclcpp::Parameter &param);

  void resetTracker();
  void resetRearHandoff();
  void publishRearDebug(
      const std::string &stage, const std::string &reason,
      const auto_aim_interfaces::msg::Armors::SharedPtr &msg,
      const auto_aim_interfaces::msg::Armor *focus_armor = nullptr);
  void publishSelectionDebug(const auto_aim_interfaces::msg::Target &selected,
                             bool front_fresh, bool rear_fresh);
  const char *rearHandoffStateName() const;

  // Serial port (physical MCU access is opt-in via use_physical_serial;
  // integrated modes leave it false so sentry_hardware_bridge owns the MCU)
  bool use_physical_serial_ = false;
  std::unique_ptr<IoContext> owned_ctx_;
  std::string device_name_;
  std::unique_ptr<drivers::serial_driver::SerialPortConfig> device_config_;
  std::unique_ptr<drivers::serial_driver::SerialDriver> serial_driver_;

  // Param client to set detect_color
  using ResultFuturePtr =
      std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>>;
  bool initial_set_param_ = false;
  uint8_t previous_receive_color_ = 0;
  std::string detector_type_; // "openvino" or "opencv"
  bool dual_camera_ = false;
  rclcpp::AsyncParametersClient::SharedPtr openvino_param_client_;
  rclcpp::AsyncParametersClient::SharedPtr rear_openvino_param_client_;
  rclcpp::AsyncParametersClient::SharedPtr detector_param_client_;
  rclcpp::AsyncParametersClient::SharedPtr rear_detector_param_client_;
  ResultFuturePtr set_param_future_;

  // Retry mechanism to ensure both detectors get detect_color
  void retrySetColor();
  rclcpp::TimerBase::SharedPtr color_retry_timer_;
  bool front_color_set_ = false;
  bool rear_color_set_ = false;
  bool rune_color_set_ = false;
  rclcpp::AsyncParametersClient::SharedPtr rune_detector_param_client_;

  // Rune mode control (MCU triggers via rune_enable bit)
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr rune_detector_mode_client_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr rune_solver_mode_client_;
  bool previous_rune_enable_ = false;

  // Service client to reset tracker
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_tracker_client_;

  // Aimimg point receiving from serial port for visualization
  visualization_msgs::msg::Marker aiming_point_;

  // Broadcast tf from odom to gimbal_link
  double timestamp_offset_ = 0;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<auto_aim_interfaces::msg::Target>::SharedPtr target_sub_;
  rclcpp::Subscription<auto_aim_interfaces::msg::Target>::SharedPtr
      front_target_sub_;
  rclcpp::Subscription<auto_aim_interfaces::msg::Armors>::SharedPtr
      rear_armors_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<rm_decision_interfaces::msg::RobotControl>::SharedPtr
      robot_control_sub_;
  rclcpp::Subscription<example_interfaces::msg::Float32>::SharedPtr
      cmd_spin_sub_;
  rclcpp::Subscription<auto_aim_interfaces::msg::GimbalCmd>::SharedPtr
      gimbal_cmd_sub_;

  // Transmit referee system
  rclcpp::Publisher<rm_decision_interfaces::msg::AllRobotHP>::SharedPtr
      all_robot_hp_pub_;
  rclcpp::Publisher<rm_decision_interfaces::msg::RobotStatus>::SharedPtr
      robot_status_pub_;
  rclcpp::Publisher<rm_decision_interfaces::msg::GameStatus>::SharedPtr
      game_status_pub_;

  // Receive packet (Referee system)
  rm_decision_interfaces::msg::AllRobotHP all_robot_hp_;
  rm_decision_interfaces::msg::RobotStatus robot_status_;
  rm_decision_interfaces::msg::GameStatus game_status_;

  // For debug usage
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr latency_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr rear_debug_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::Target>::SharedPtr
      selected_target_pub_;

  auto_aim_interfaces::msg::Target latest_front_target_;
  auto_aim_interfaces::msg::Target latest_rear_target_;
  rclcpp::Time latest_front_target_time_;
  rclcpp::Time latest_rear_target_time_;
  bool latest_rear_target_allow_fire_ = false;
  bool has_gimbal_state_ = false;
  bool small_yaw_ready_ = false;
  double big_yaw_abs_ = 0.0;
  double small_yaw_abs_ = 0.0;
  double small_yaw_rel_ = 0.0;
  RearHandoffState rear_handoff_state_ = RearHandoffState::IDLE;
  std::string rear_candidate_id_;
  std::string rear_candidate_type_;
  double rear_candidate_rel_yaw_ = 0.0;
  int rear_candidate_confirm_count_ = 0;
  std::string rear_locked_id_;
  std::string rear_locked_type_;
  double rear_handoff_yaw_ = 0.0;
  double rear_camera_yaw_offset_ = 3.14159265358979323846;
  double rear_lock_rel_yaw_th_ = 15.0 * 3.14159265358979323846 / 180.0;
  double rear_handoff_done_th_ = 5.0 * 3.14159265358979323846 / 180.0;
  double rear_handoff_timeout_sec_ = 2.0;
  int rear_lock_confirm_frames_ = 3;
  double target_timeout_sec_ = 0.25;
  double rear_target_default_radius_ = 0.26;
  rclcpp::Time rear_handoff_start_time_;

  std::thread receive_thread_;
};
} // namespace rm_serial_driver

#endif // RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_
