// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.

#include <tf2/LinearMath/Quaternion.h>

#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/utilities.hpp>
#include <serial_driver/serial_driver.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// C++ system
#include <cmath>
#include <cstdint>
#include <functional>
#include <iomanip>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "rm_serial_driver/crc.hpp"
#include "rm_serial_driver/packet.hpp"
#include "rm_serial_driver/rm_serial_driver.hpp"
#include <example_interfaces/msg/float32.hpp>

namespace rm_serial_driver {
namespace {
const char *detectColorName(const uint8_t detect_color) {
  switch (detect_color) {
  case 0:
    return "RED";
  case 1:
    return "BLUE";
  default:
    return "UNKNOWN";
  }
}

double wrapAngle(const double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

double angleDistance(const double a, const double b) {
  return std::abs(wrapAngle(a - b));
}

uint8_t guessArmorCount(const std::string &number, const std::string &type) {
  if (number == "outpost") {
    return 3;
  }
  return 4;
}

double rearArmorYawInCamera(const auto_aim_interfaces::msg::Armor &armor) {
  const auto &p = armor.pose.position;
  return std::atan2(-p.x, p.z);
}

double rearArmorRange(const auto_aim_interfaces::msg::Armor &armor) {
  const auto &p = armor.pose.position;
  return std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
}

const auto_aim_interfaces::msg::Armor *
selectClosestArmor(const std::vector<auto_aim_interfaces::msg::Armor> &armors) {
  if (armors.empty()) {
    return nullptr;
  }

  const auto *best_armor = &armors.front();
  for (const auto &armor : armors) {
    if (armor.distance_to_image_center <
        best_armor->distance_to_image_center) {
      best_armor = &armor;
    }
  }
  return best_armor;
}

const auto_aim_interfaces::msg::Armor *findArmorByNumberPreferType(
    const std::vector<auto_aim_interfaces::msg::Armor> &armors,
    const std::string &number, const std::string &type) {
  const auto_aim_interfaces::msg::Armor *same_type = nullptr;
  const auto_aim_interfaces::msg::Armor *same_number = nullptr;

  for (const auto &armor : armors) {
    if (armor.number != number) {
      continue;
    }

    if (same_number == nullptr ||
        armor.distance_to_image_center <
            same_number->distance_to_image_center) {
      same_number = &armor;
    }

    if (armor.type == type &&
        (same_type == nullptr ||
         armor.distance_to_image_center <
             same_type->distance_to_image_center)) {
      same_type = &armor;
    }
  }

  return same_type != nullptr ? same_type : same_number;
}

double safeAgeSeconds(const rclcpp::Time &now, const rclcpp::Time &stamp) {
  if (now.get_clock_type() != stamp.get_clock_type()) {
    return -1.0;
  }
  return (now - stamp).seconds();
}
} // namespace

RMSerialDriver::RMSerialDriver(const rclcpp::NodeOptions &options)
    : Node("rm_serial_driver", options), owned_ctx_{new IoContext(2)},
      serial_driver_{new drivers::serial_driver::SerialDriver(*owned_ctx_)} {
  RCLCPP_INFO(get_logger(), "Start RMSerialDriver!");

  getParams();
  latest_front_target_time_ = this->now();
  latest_rear_target_time_ = this->now();

  // TF broadcaster
  timestamp_offset_ = this->declare_parameter("timestamp_offset", 0.0);
  rear_camera_yaw_offset_ =
      this->declare_parameter("rear_camera_yaw_offset", 3.14159265358979323846);
  rear_lock_rel_yaw_th_ = this->declare_parameter(
      "rear_lock_rel_yaw_th", 15.0 * 3.14159265358979323846 / 180.0);
  rear_handoff_done_th_ =
      this->declare_parameter("rear_handoff_done_th", 5.0 * 3.14159265358979323846 / 180.0);
  rear_handoff_timeout_sec_ =
      this->declare_parameter("rear_handoff_timeout_sec", 2.0);
  rear_lock_confirm_frames_ =
      this->declare_parameter("rear_lock_confirm_frames", 3);
  target_timeout_sec_ = this->declare_parameter("target_timeout_sec", 0.25);
  rear_target_default_radius_ =
      this->declare_parameter("rear_target_default_radius", 0.26);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  // Create Publisher
  latency_pub_ = this->create_publisher<std_msgs::msg::Float64>("/latency", 10);
  rear_debug_pub_ =
      this->create_publisher<std_msgs::msg::String>("/tracker/rear_debug", 10);
  marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
      "/aiming_point", 10);

  all_robot_hp_pub_ =
      this->create_publisher<rm_decision_interfaces::msg::AllRobotHP>(
          "/all_robot_hp", 3);
  robot_status_pub_ =
      this->create_publisher<rm_decision_interfaces::msg::RobotStatus>(
          "/robot_status", 10);
  game_status_pub_ =
      this->create_publisher<rm_decision_interfaces::msg::GameStatus>(
          "/game_status", 1);
  selected_target_pub_ =
      this->create_publisher<auto_aim_interfaces::msg::Target>(
          "/tracker/target", rclcpp::SensorDataQoS());

  detector_type_ = this->declare_parameter("detector_type", "openvino");
  dual_camera_ = this->declare_parameter("dual_camera", false);

  // Create parameter clients for both detector types
  openvino_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(
      this, "/front/armor_detector_openvino");
  if (dual_camera_) {
    rear_openvino_param_client_ =
        std::make_shared<rclcpp::AsyncParametersClient>(
            this, "/rear/armor_detector_openvino");
  }
  detector_param_client_ =
      std::make_shared<rclcpp::AsyncParametersClient>(this,
                                                      "/front/armor_detector");
  if (dual_camera_) {
    rear_detector_param_client_ =
        std::make_shared<rclcpp::AsyncParametersClient>(this,
                                                        "/rear/armor_detector");
  } else {
    rear_color_set_ = true;  // No rear camera, mark as done
  }

  // Rune detector param client (color is inverted for rune)
  rune_detector_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(
      this, "/rune_detector");

  // Rune mode service clients
  rune_detector_mode_client_ =
      this->create_client<std_srvs::srv::SetBool>("/rune_detector/set_mode");
  rune_solver_mode_client_ =
      this->create_client<std_srvs::srv::SetBool>("/rune_solver/set_mode");

  // Retry timer: ensures both detectors receive detect_color even if
  // their param services aren't ready when the first color packet arrives
  color_retry_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(500),
      std::bind(&RMSerialDriver::retrySetColor, this));

  // Tracker reset service client
  reset_tracker_client_ =
      this->create_client<std_srvs::srv::Trigger>("/tracker/reset");

  use_physical_serial_ = this->declare_parameter("use_physical_serial", false);
  if (use_physical_serial_) {
    try {
      serial_driver_->init_port(device_name_, *device_config_);
      if (!serial_driver_->port()->is_open()) {
        serial_driver_->port()->open();
        receive_thread_ = std::thread(&RMSerialDriver::receiveDataVision, this);
      }
    } catch (const std::exception &ex) {
      RCLCPP_ERROR(get_logger(), "Error creating serial port: %s - %s",
                   device_name_.c_str(), ex.what());
      throw ex;
    }
  } else {
    RCLCPP_INFO(get_logger(),
                "Physical MCU serial disabled (use_physical_serial=false); "
                "the MCU link must be owned by sentry_hardware_bridge or "
                "enabled explicitly for vision standalone");
  }

  aiming_point_.header.frame_id = "odom";
  aiming_point_.ns = "aiming_point";
  aiming_point_.type = visualization_msgs::msg::Marker::SPHERE;
  aiming_point_.action = visualization_msgs::msg::Marker::ADD;
  aiming_point_.scale.x = aiming_point_.scale.y = aiming_point_.scale.z = 0.12;
  aiming_point_.color.r = 1.0;
  aiming_point_.color.g = 1.0;
  aiming_point_.color.b = 1.0;
  aiming_point_.color.a = 1.0;
  aiming_point_.lifetime = rclcpp::Duration::from_seconds(0.1);

  // Create Subscription
  front_target_sub_ =
      this->create_subscription<auto_aim_interfaces::msg::Target>(
          "/front/tracker/target", rclcpp::SensorDataQoS(),
          std::bind(&RMSerialDriver::updateFrontTarget, this,
                    std::placeholders::_1));
  rear_armors_sub_ =
      this->create_subscription<auto_aim_interfaces::msg::Armors>(
          "/rear/detector/armors", rclcpp::SensorDataQoS(),
          std::bind(&RMSerialDriver::updateRearArmors, this,
                    std::placeholders::_1));
  cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel_chassis", 10,
      std::bind(&RMSerialDriver::sendDataTwist, this, std::placeholders::_1));
  robot_control_sub_ =
      this->create_subscription<rm_decision_interfaces::msg::RobotControl>(
          "/robot_control", rclcpp::QoS(rclcpp::KeepLast(1)),
          std::bind(&RMSerialDriver::sendRobotControl, this,
                    std::placeholders::_1));
  cmd_spin_sub_ = this->create_subscription<example_interfaces::msg::Float32>(
      "/cmd_spin", 10,
      std::bind(&RMSerialDriver::sendCmdSpin, this, std::placeholders::_1));
  gimbal_cmd_sub_ =
      this->create_subscription<auto_aim_interfaces::msg::GimbalCmd>(
          "/rune_solver/cmd_gimbal", rclcpp::SensorDataQoS(),
          std::bind(&RMSerialDriver::sendDataRune, this,
                    std::placeholders::_1));
}

RMSerialDriver::~RMSerialDriver() {
  if (receive_thread_.joinable()) {
    receive_thread_.join();
  }

  if (use_physical_serial_ && serial_driver_->port()->is_open()) {
    serial_driver_->port()->close();
  }

  if (owned_ctx_) {
    owned_ctx_->waitForExit();
  }
}

void RMSerialDriver::receiveDataVision() {
  std::vector<uint8_t> header(1);
  std::vector<uint8_t> data;
  data.reserve(sizeof(ReceivePacketVision));

  while (rclcpp::ok()) {
    try {
      serial_driver_->port()->receive(header);
      std::vector<uint8_t> data;
      data.reserve(sizeof(ReceivePacketVision));
      switch (header[0]) {
      case 0x5A: {
        data.resize(sizeof(ReceivePacketVision) - 1);
        serial_driver_->port()->receive(data);

        data.insert(data.begin(), header[0]);
        ReceivePacketVision packet = fromVector<ReceivePacketVision>(data);

        bool crc_ok = crc16::Verify_CRC16_Check_Sum(
            reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
        if (crc_ok) {
          if (!initial_set_param_ ||
              packet.detect_color != previous_receive_color_) {
            RCLCPP_INFO(get_logger(), "Set detect_color = %u (%s)",
                        packet.detect_color,
                        detectColorName(packet.detect_color));
            previous_receive_color_ = packet.detect_color;
            front_color_set_ = false;
            rear_color_set_ = false;
            rune_color_set_ = false;
            setParam(rclcpp::Parameter("detect_color", packet.detect_color));
          }

          if (packet.reset_tracker) {
            resetTracker();
          }

          // Rune mode control from MCU
          if (packet.rune_enable != previous_rune_enable_) {
            previous_rune_enable_ = packet.rune_enable;
            RCLCPP_INFO(get_logger(), "Rune mode %s (from MCU)",
                        packet.rune_enable ? "ENABLED" : "DISABLED");
            auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
            request->data = packet.rune_enable;
            if (rune_detector_mode_client_->service_is_ready()) {
              rune_detector_mode_client_->async_send_request(request);
            } else {
              RCLCPP_WARN(get_logger(),
                          "rune_detector/set_mode service not ready");
            }
            if (rune_solver_mode_client_->service_is_ready()) {
              rune_solver_mode_client_->async_send_request(request);
            } else {
              RCLCPP_WARN(get_logger(),
                          "rune_solver/set_mode service not ready");
            }
          }

          geometry_msgs::msg::TransformStamped t;
          timestamp_offset_ =
              this->get_parameter("timestamp_offset").as_double();
          t.header.stamp =
              this->now() + rclcpp::Duration::from_seconds(timestamp_offset_);
          t.header.frame_id = "odom";
          t.child_frame_id = "gimbal_link";
          tf2::Quaternion q;
          q.setRPY(packet.roll, packet.pitch, packet.yaw);
          t.transform.rotation = tf2::toMsg(q);
          tf_broadcaster_->sendTransform(t);

          if (abs(packet.aim_x) > 0.01) {
            aiming_point_.header.stamp = this->now();
            aiming_point_.pose.position.x = packet.aim_x;
            aiming_point_.pose.position.y = packet.aim_y;
            aiming_point_.pose.position.z = packet.aim_z;
            marker_pub_->publish(aiming_point_);
          }
        } else {
          RCLCPP_ERROR(get_logger(), "CRC error!");
        }
      } break;
      case 0x5E:
        receiveDataGimbalState(header);
        break;
      case 0x5B:
        receiveDataAllRobotHP(header);
        break;
      case 0x5C:
        receiveDataGameStatus(header);
        break;
      case 0x5D:
        receiveDataRobotStatus(header);
        break;
      default:
        RCLCPP_WARN(get_logger(), "Unknown header received: %02X", header[0]);
        break;
      }
    } catch (const std::exception &ex) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 20,
                            "Error while receiving data: %s", ex.what());
      reopenPort();
    }
  }
}

void RMSerialDriver::receiveDataGimbalState(std::vector<uint8_t> header) {
  std::vector<uint8_t> data;
  data.reserve(sizeof(ReceivePacketGimbalState));

  try {
    data.resize(sizeof(ReceivePacketGimbalState) - 1);
    serial_driver_->port()->receive(data);

    data.insert(data.begin(), header[0]);
    ReceivePacketGimbalState packet = fromVector<ReceivePacketGimbalState>(data);

    bool crc_ok = crc16::Verify_CRC16_Check_Sum(
        reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
    if (crc_ok) {
      has_gimbal_state_ = true;
      small_yaw_ready_ = packet.small_yaw_ready;
      big_yaw_abs_ = packet.big_yaw_abs;
      small_yaw_abs_ = packet.small_yaw_abs;
      small_yaw_rel_ = packet.small_yaw_rel;
    } else {
      RCLCPP_ERROR(get_logger(), "CRC error!");
    }
  } catch (const std::exception &ex) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 20,
                          "Error while receiving gimbal state: %s", ex.what());
    reopenPort();
  }
}

void RMSerialDriver::receiveDataAllRobotHP(std::vector<uint8_t> header) {
  std::vector<uint8_t> data;
  data.reserve(sizeof(ReceivePacketAllRobotHP));

  try {
    data.resize(sizeof(ReceivePacketAllRobotHP) - 1);
    serial_driver_->port()->receive(data);

    data.insert(data.begin(), header[0]);
    ReceivePacketAllRobotHP packet = fromVector<ReceivePacketAllRobotHP>(data);

    bool crc_ok = crc16::Verify_CRC16_Check_Sum(
        reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
    if (crc_ok) {
      all_robot_hp_.red_1_robot_hp = packet.red_1_robot_hp;
      all_robot_hp_.red_2_robot_hp = packet.red_2_robot_hp;
      all_robot_hp_.red_3_robot_hp = packet.red_3_robot_hp;
      all_robot_hp_.red_4_robot_hp = packet.red_4_robot_hp;
      all_robot_hp_.red_5_robot_hp = packet.red_5_robot_hp;
      all_robot_hp_.red_7_robot_hp = packet.red_7_robot_hp;
      all_robot_hp_.red_base_hp = packet.red_base_hp;
      all_robot_hp_.red_outpost_hp = packet.red_outpost_hp;
      all_robot_hp_.blue_1_robot_hp = packet.blue_1_robot_hp;
      all_robot_hp_.blue_2_robot_hp = packet.blue_2_robot_hp;
      all_robot_hp_.blue_3_robot_hp = packet.blue_3_robot_hp;
      all_robot_hp_.blue_4_robot_hp = packet.blue_4_robot_hp;
      all_robot_hp_.blue_5_robot_hp = packet.blue_5_robot_hp;
      all_robot_hp_.blue_7_robot_hp = packet.blue_7_robot_hp;
      all_robot_hp_.blue_base_hp = packet.blue_base_hp;
      all_robot_hp_.blue_outpost_hp = packet.blue_outpost_hp;

      all_robot_hp_pub_->publish(all_robot_hp_);
    } else {
      RCLCPP_ERROR(get_logger(), "CRC error!");
    }
  } catch (const std::exception &ex) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 20,
                          "Error while receiving data: %s", ex.what());
    reopenPort();
  }
}

void RMSerialDriver::receiveDataGameStatus(std::vector<uint8_t> header) {
  std::vector<uint8_t> data;
  data.reserve(sizeof(ReceivePacketGameStatus));

  try {
    data.resize(sizeof(ReceivePacketGameStatus) - 1);
    serial_driver_->port()->receive(data);

    data.insert(data.begin(), header[0]);
    ReceivePacketGameStatus packet = fromVector<ReceivePacketGameStatus>(data);

    bool crc_ok = crc16::Verify_CRC16_Check_Sum(
        reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
    if (crc_ok) {
      game_status_.game_progress = packet.game_progress;
      game_status_.stage_remain_time = packet.stage_remain_time;

      game_status_pub_->publish(game_status_);
    } else {
      RCLCPP_ERROR(get_logger(), "CRC error!");
    }
  } catch (const std::exception &ex) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 20,
                          "Error while receiving data: %s", ex.what());
    reopenPort();
  }
}

void RMSerialDriver::receiveDataRobotStatus(std::vector<uint8_t> header) {
  std::vector<uint8_t> data;
  data.reserve(sizeof(ReceivePacketRobotStatus));

  try {
    data.resize(sizeof(ReceivePacketRobotStatus) - 1);
    serial_driver_->port()->receive(data);

    data.insert(data.begin(), header[0]);
    ReceivePacketRobotStatus packet =
        fromVector<ReceivePacketRobotStatus>(data);

    bool crc_ok = crc16::Verify_CRC16_Check_Sum(
        reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
    if (crc_ok) {
      robot_status_.robot_id = packet.robot_id;
      robot_status_.current_hp = packet.current_hp;
      robot_status_.shooter_heat = packet.shooter_heat;
      robot_status_.team_color = packet.team_color;
      robot_status_.is_attacked = packet.is_attacked;

      robot_status_pub_->publish(robot_status_);
    } else {
      RCLCPP_ERROR(get_logger(), "CRC error!");
    }
  } catch (const std::exception &ex) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 20,
                          "Error while receiving data: %s", ex.what());
    reopenPort();
  }
}
//得判断数字识别映射是否准确
void RMSerialDriver::sendDataVision(
    const auto_aim_interfaces::msg::Target::SharedPtr msg) {
  if (!use_physical_serial_) {
    return;
  }
  const static std::map<std::string, uint8_t> ID_UNIT8_MAP{
      {"", 0},  {"outpost", 0}, {"1", 1}, {"1", 1},     {"2", 2},
      {"3", 3}, {"4", 4},       {"5", 5}, {"guard", 6}, {"base", 7}};

  try {
    SendPacketVision packet;
    packet.tracking = msg->tracking;
    packet.allow_fire = latest_rear_target_allow_fire_;
    packet.id = ID_UNIT8_MAP.at(msg->id);
    packet.armors_num = msg->armors_num;
    packet.x = msg->position.x;
    packet.y = msg->position.y;
    packet.z = msg->position.z;
    packet.yaw = msg->yaw;
    packet.vx = msg->velocity.x;
    packet.vy = msg->velocity.y;
    packet.vz = msg->velocity.z;
    packet.v_yaw = msg->v_yaw;
    packet.r1 = msg->radius_1;
    packet.r2 = msg->radius_2;
    packet.dz = msg->dz;
    packet.dz2 = msg->dz2;
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet),
                                  sizeof(packet));

    std::vector<uint8_t> data = toVector(packet);

    serial_driver_->port()->send(data);

    std_msgs::msg::Float64 latency;
    latency.data = (this->now() - msg->header.stamp).seconds() * 1000.0;
    RCLCPP_DEBUG_STREAM(
        get_logger(), "Total latency: " + std::to_string(latency.data) + "ms");
    latency_pub_->publish(latency);
  } catch (const std::exception &ex) {
    RCLCPP_ERROR(get_logger(), "Error while sending data: %s", ex.what());
    reopenPort();
  }
}

void RMSerialDriver::updateFrontTarget(
    const auto_aim_interfaces::msg::Target::SharedPtr msg) {
  latest_front_target_ = *msg;
  latest_front_target_time_ = this->now();
  publishSelectedTarget();
}

void RMSerialDriver::updateRearArmors(
    const auto_aim_interfaces::msg::Armors::SharedPtr msg) {
  auto_aim_interfaces::msg::Target target;
  const auto now = this->now();
  const auto *closest_armor = selectClosestArmor(msg->armors);
  target.header = msg->header;
  target.header.frame_id = "odom";
  target.tracking = false;

  if (!has_gimbal_state_ ) {
    publishRearDebug("rear_armors", "gimbal_state_not_ready", msg,
                     closest_armor);
    resetRearHandoff();
    latest_rear_target_ = target;
    latest_rear_target_time_ = now;
    publishSelectedTarget();
    return;
  }

  if (msg->armors.empty()) {
    if (rear_handoff_state_ == RearHandoffState::HANDOFF) {
      const bool handoff_done =
          angleDistance(big_yaw_abs_, rear_handoff_yaw_) <= rear_handoff_done_th_;
      const bool handoff_timeout =
          (now - rear_handoff_start_time_).seconds() >= rear_handoff_timeout_sec_;

      if (!handoff_done && !handoff_timeout) {
        publishRearDebug("rear_armors", "handoff_blind_follow", msg, nullptr);
        target = latest_rear_target_;
        target.header = msg->header;
        target.header.frame_id = "odom";
        target.tracking = true;
        target.id = rear_locked_id_;
        target.yaw = rear_handoff_yaw_;
        latest_rear_target_ = target;
        latest_rear_target_time_ = now;
        publishSelectedTarget();
        return;
      }
    }

    publishRearDebug("rear_armors", "detector_armors_empty", msg, nullptr);
    resetRearHandoff();
    latest_rear_target_ = target;
    latest_rear_target_time_ = now;
    publishSelectedTarget();
    return;
  }

  if (closest_armor == nullptr) {
    publishRearDebug("rear_armors", "closest_armor_null", msg, nullptr);
    resetRearHandoff();
    latest_rear_target_ = target;
    latest_rear_target_time_ = now;
    publishSelectedTarget();
    return;
  }

  if (rear_handoff_state_ == RearHandoffState::IDLE) {
    publishRearDebug("rear_armors", "start_acquiring", msg, closest_armor);
    rear_handoff_state_ = RearHandoffState::ACQUIRING;
    rear_candidate_id_ = closest_armor->number;
    rear_candidate_type_ = closest_armor->type;
    rear_candidate_rel_yaw_ = rearArmorYawInCamera(*closest_armor);
    rear_candidate_confirm_count_ = 1;

    latest_rear_target_ = target;
    latest_rear_target_time_ = now;
    publishSelectedTarget();
    return;
  }

  if (rear_handoff_state_ == RearHandoffState::ACQUIRING) {
    const auto *candidate_armor = findArmorByNumberPreferType(
        msg->armors, rear_candidate_id_, rear_candidate_type_);

    if (candidate_armor == nullptr) {
      publishRearDebug("rear_armors", "candidate_lost_reset_to_closest", msg,
                       closest_armor);
      rear_candidate_id_ = closest_armor->number;
      rear_candidate_type_ = closest_armor->type;
      rear_candidate_rel_yaw_ = rearArmorYawInCamera(*closest_armor);
      rear_candidate_confirm_count_ = 1;

      latest_rear_target_ = target;
      latest_rear_target_time_ = now;
      publishSelectedTarget();
      return;
    }

    const double candidate_rel_yaw = rearArmorYawInCamera(*candidate_armor);
    if (angleDistance(candidate_rel_yaw, rear_candidate_rel_yaw_) <=
        rear_lock_rel_yaw_th_) {
      rear_candidate_confirm_count_++;
    } else {
      rear_candidate_confirm_count_ = 1;
    }

    rear_candidate_id_ = candidate_armor->number;
    rear_candidate_type_ = candidate_armor->type;
    rear_candidate_rel_yaw_ = candidate_rel_yaw;

    if (rear_candidate_confirm_count_ < rear_lock_confirm_frames_) {
      publishRearDebug("rear_armors", "waiting_confirm_frames", msg,
                       candidate_armor);
      latest_rear_target_ = target;
      latest_rear_target_time_ = now;
      publishSelectedTarget();
      return;
    }

    rear_handoff_state_ = RearHandoffState::HANDOFF;
    rear_locked_id_ = rear_candidate_id_;
    rear_locked_type_ = rear_candidate_type_;
    rear_handoff_yaw_ =
        wrapAngle(big_yaw_abs_ + rear_camera_yaw_offset_ + candidate_rel_yaw);
    rear_handoff_start_time_ = now;
    publishRearDebug("rear_armors", "handoff_locked", msg, candidate_armor);
  }

  const auto *locked_armor = findArmorByNumberPreferType(
      msg->armors, rear_locked_id_, rear_locked_type_);
  if (locked_armor != nullptr) {
    publishRearDebug("rear_armors", "tracking_locked_armor", msg,
                     locked_armor);
    rear_locked_type_ = locked_armor->type;
    const double range = rearArmorRange(*locked_armor);
    target.position.x = range * std::cos(rear_handoff_yaw_);
    target.position.y = range * std::sin(rear_handoff_yaw_);
  } else {
    const bool handoff_done =
        angleDistance(big_yaw_abs_, rear_handoff_yaw_) <= rear_handoff_done_th_;
    const bool handoff_timeout =
        (now - rear_handoff_start_time_).seconds() >= rear_handoff_timeout_sec_;

    if (!handoff_done && !handoff_timeout) {
      publishRearDebug("rear_armors", "locked_armor_missing_blind_follow", msg,
                       nullptr);
      target = latest_rear_target_;
      target.header = msg->header;
      target.header.frame_id = "odom";
      target.tracking = true;
      target.id = rear_locked_id_;
      target.yaw = rear_handoff_yaw_;
      latest_rear_target_ = target;
      latest_rear_target_time_ = now;
      publishSelectedTarget();
      return;
    }

    publishRearDebug("rear_armors", "locked_armor_missing_reset", msg, nullptr);
    resetRearHandoff();
    latest_rear_target_ = target;
    latest_rear_target_time_ = now;
    publishSelectedTarget();
    return;
  }

  target.tracking = true;
  target.id = rear_locked_id_;
  target.armors_num = guessArmorCount(rear_locked_id_, rear_locked_type_);
  target.position.z = 0.0;
  target.velocity.x = 0.0;
  target.velocity.y = 0.0;
  target.velocity.z = 0.0;
  target.yaw = rear_handoff_yaw_;
  target.v_yaw = 0.0;
  target.radius_1 = rear_target_default_radius_;
  target.radius_2 = rear_target_default_radius_;
  target.dz = 0.0;
  target.dz2 = 0.0;


  latest_rear_target_ = target;
  latest_rear_target_time_ = now;
  publishSelectedTarget();
}

void RMSerialDriver::publishSelectedTarget() {
  const auto now = this->now();
  const bool front_fresh =
      latest_front_target_.tracking &&
      ((now - latest_front_target_time_).seconds() < target_timeout_sec_);
  const bool rear_fresh =
      latest_rear_target_.tracking &&
      ((now - latest_rear_target_time_).seconds() < target_timeout_sec_);

  auto selected = std::make_shared<auto_aim_interfaces::msg::Target>();
  if (front_fresh) {
    *selected = latest_front_target_;
    latest_rear_target_allow_fire_ = true;
    resetRearHandoff();
  } else if (rear_fresh) {
    *selected = latest_rear_target_;
    latest_rear_target_allow_fire_ = false;
  } else {
    selected->header.stamp = now;
    selected->header.frame_id = "odom";
    selected->tracking = false;
    latest_rear_target_allow_fire_ = false;
  }

  publishSelectionDebug(*selected, front_fresh, rear_fresh);
  selected_target_pub_->publish(*selected);
  sendDataVision(selected);
}

void RMSerialDriver::publishRearDebug(
    const std::string &stage, const std::string &reason,
    const auto_aim_interfaces::msg::Armors::SharedPtr &msg,
    const auto_aim_interfaces::msg::Armor *focus_armor) {
  std_msgs::msg::String debug_msg;
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3);
  oss << "stage=" << stage;
  oss << " reason=" << reason;
  oss << " state=" << rearHandoffStateName();
  oss << " armors=" << msg->armors.size();
  oss << " has_gimbal_state=" << (has_gimbal_state_ ? 1 : 0);
  oss << " small_yaw_ready=" << (small_yaw_ready_ ? 1 : 0);
  oss << " candidate_confirm=" << rear_candidate_confirm_count_ << "/"
      << rear_lock_confirm_frames_;
  oss << " candidate_id=" << rear_candidate_id_;
  oss << " candidate_type=" << rear_candidate_type_;
  oss << " locked_id=" << rear_locked_id_;
  oss << " locked_type=" << rear_locked_type_;
  oss << " big_yaw_abs=" << big_yaw_abs_;
  oss << " rear_handoff_yaw=" << rear_handoff_yaw_;
  oss << " rear_camera_yaw_offset=" << rear_camera_yaw_offset_;
  if (focus_armor != nullptr) {
    oss << " focus_id=" << focus_armor->number;
    oss << " focus_type=" << focus_armor->type;
    oss << " focus_rel_yaw=" << rearArmorYawInCamera(*focus_armor);
    oss << " focus_center_dis=" << focus_armor->distance_to_image_center;
    oss << " focus_range=" << rearArmorRange(*focus_armor);
  }
  debug_msg.data = oss.str();
  rear_debug_pub_->publish(debug_msg);

  RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "%s",
                       debug_msg.data.c_str());
}

void RMSerialDriver::publishSelectionDebug(
    const auto_aim_interfaces::msg::Target &selected, const bool front_fresh,
    const bool rear_fresh) {
  std_msgs::msg::String debug_msg;
  std::ostringstream oss;
  const auto now = this->now();
  const double front_age = safeAgeSeconds(now, latest_front_target_time_);
  const double rear_age = safeAgeSeconds(now, latest_rear_target_time_);
  oss << std::fixed << std::setprecision(3);
  oss << "stage=selected_target";
  oss << " selected_tracking=" << (selected.tracking ? 1 : 0);
  oss << " selected_id=" << selected.id;
  oss << " front_tracking=" << (latest_front_target_.tracking ? 1 : 0);
  oss << " front_fresh=" << (front_fresh ? 1 : 0);
  oss << " rear_tracking=" << (latest_rear_target_.tracking ? 1 : 0);
  oss << " rear_fresh=" << (rear_fresh ? 1 : 0);
  oss << " front_age=" << front_age;
  oss << " rear_age=" << rear_age;
  if (front_fresh) {
    oss << " selected_source=front";
  } else if (rear_fresh) {
    oss << " selected_source=rear";
  } else {
    oss << " selected_source=none";
  }
  debug_msg.data = oss.str();
  rear_debug_pub_->publish(debug_msg);
}

const char *RMSerialDriver::rearHandoffStateName() const {
  switch (rear_handoff_state_) {
  case RearHandoffState::IDLE:
    return "IDLE";
  case RearHandoffState::ACQUIRING:
    return "ACQUIRING";
  case RearHandoffState::HANDOFF:
    return "HANDOFF";
  default:
    return "UNKNOWN";
  }
}

void RMSerialDriver::sendDataTwist(
    const geometry_msgs::msg::Twist::SharedPtr msg) {
  if (!use_physical_serial_) {
    return;
  }
  try {
    SendPacketTwist packet;
    packet.linear_x = msg->linear.x;
    packet.linear_y = msg->linear.y;
    packet.linear_z = msg->linear.z;
    packet.angular_x = msg->angular.x;
    packet.angular_y = msg->angular.y;
    packet.angular_z = msg->angular.z;
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet),
                                  sizeof(packet));

    std::vector<uint8_t> data = toVector(packet);

    serial_driver_->port()->send(data);

  } catch (const std::exception &ex) {
    RCLCPP_ERROR(get_logger(), "Error while sending data: %s", ex.what());
    reopenPort();
  }
}

void RMSerialDriver::sendRobotControl(
    const rm_decision_interfaces::msg::RobotControl::SharedPtr msg) {
  if (!use_physical_serial_) {
    return;
  }
  try {
    if (msg->chassis_spin_mode !=
            rm_decision_interfaces::msg::RobotControl::CHASSIS_SPIN_MODE_SINE &&
        msg->chassis_spin_mode !=
            rm_decision_interfaces::msg::RobotControl::CHASSIS_SPIN_MODE_CONSTANT) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "ignoring robot_control with unknown "
                           "chassis_spin_mode=%u",
                           static_cast<unsigned int>(msg->chassis_spin_mode));
      return;
    }
    SendPacketRobotControl packet;
    packet.stop_gimbal_scan = msg->stop_gimbal_scan ? 1U : 0U;
    packet.chassis_spin_mode = msg->chassis_spin_mode;
    packet.reserved = 0U;
    packet.chassis_spin_vel = msg->chassis_spin_vel;

    crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet),
                                  sizeof(packet));
    std::vector<uint8_t> data = toVector(packet);
    serial_driver_->port()->send(data);

  } catch (const std::exception &ex) {
    RCLCPP_ERROR(get_logger(), "Error while sending data: %s", ex.what());
    reopenPort();
  }
}

void RMSerialDriver::sendCmdSpin(
    const example_interfaces::msg::Float32::SharedPtr msg) {
  if (!use_physical_serial_) {
    return;
  }
  try {
    SendPacketRobotControl packet;
    packet.stop_gimbal_scan = 0U;
    packet.chassis_spin_mode = 0U;  // /cmd_spin carries no mode: keep sine
    packet.reserved = 0U;
    packet.chassis_spin_vel = msg->data;
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet),
                                  sizeof(packet));
    std::vector<uint8_t> data = toVector(packet);
    serial_driver_->port()->send(data);
  } catch (const std::exception &ex) {
    RCLCPP_ERROR(get_logger(), "Error while sending cmd_spin: %s", ex.what());
    reopenPort();
  }
}

void RMSerialDriver::sendDataRune(
    const auto_aim_interfaces::msg::GimbalCmd::SharedPtr msg) {
  if (!use_physical_serial_) {
    return;
  }
  try {
    SendPacketRune packet;
    packet.yaw = msg->yaw;
    packet.pitch = msg->pitch;
    packet.yaw_diff = msg->yaw_diff;
    packet.pitch_diff = msg->pitch_diff;
    packet.distance = msg->distance;
    packet.fire_advice = msg->fire_advice;
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet),
                                  sizeof(packet));

    std::vector<uint8_t> data = toVector(packet);

    serial_driver_->port()->send(data);

  } catch (const std::exception &ex) {
    RCLCPP_ERROR(get_logger(), "Error while sending rune data: %s", ex.what());
    reopenPort();
  }
}

void RMSerialDriver::getParams() {
  using FlowControl = drivers::serial_driver::FlowControl;
  using Parity = drivers::serial_driver::Parity;
  using StopBits = drivers::serial_driver::StopBits;

  uint32_t baud_rate{};
  auto fc = FlowControl::NONE;
  auto pt = Parity::NONE;
  auto sb = StopBits::ONE;

  try {
    device_name_ = declare_parameter<std::string>("device_name", "");
  } catch (rclcpp::ParameterTypeException &ex) {
    RCLCPP_ERROR(get_logger(), "The device name provided was invalid");
    throw ex;
  }

  try {
    baud_rate = declare_parameter<int>("baud_rate", 0);
  } catch (rclcpp::ParameterTypeException &ex) {
    RCLCPP_ERROR(get_logger(), "The baud_rate provided was invalid");
    throw ex;
  }

  try {
    const auto fc_string = declare_parameter<std::string>("flow_control", "");

    if (fc_string == "none") {
      fc = FlowControl::NONE;
    } else if (fc_string == "hardware") {
      fc = FlowControl::HARDWARE;
    } else if (fc_string == "software") {
      fc = FlowControl::SOFTWARE;
    } else {
      throw std::invalid_argument{"The flow_control parameter must be one of: "
                                  "none, software, or hardware."};
    }
  } catch (rclcpp::ParameterTypeException &ex) {
    RCLCPP_ERROR(get_logger(), "The flow_control provided was invalid");
    throw ex;
  }

  try {
    const auto pt_string = declare_parameter<std::string>("parity", "");

    if (pt_string == "none") {
      pt = Parity::NONE;
    } else if (pt_string == "odd") {
      pt = Parity::ODD;
    } else if (pt_string == "even") {
      pt = Parity::EVEN;
    } else {
      throw std::invalid_argument{
          "The parity parameter must be one of: none, odd, or even."};
    }
  } catch (rclcpp::ParameterTypeException &ex) {
    RCLCPP_ERROR(get_logger(), "The parity provided was invalid");
    throw ex;
  }

  try {
    const auto sb_string = declare_parameter<std::string>("stop_bits", "");

    if (sb_string == "1" || sb_string == "1.0") {
      sb = StopBits::ONE;
    } else if (sb_string == "1.5") {
      sb = StopBits::ONE_POINT_FIVE;
    } else if (sb_string == "2" || sb_string == "2.0") {
      sb = StopBits::TWO;
    } else {
      throw std::invalid_argument{
          "The stop_bits parameter must be one of: 1, 1.5, or 2."};
    }
  } catch (rclcpp::ParameterTypeException &ex) {
    RCLCPP_ERROR(get_logger(), "The stop_bits provided was invalid");
    throw ex;
  }

  device_config_ = std::make_unique<drivers::serial_driver::SerialPortConfig>(
      baud_rate, fc, pt, sb);
}

void RMSerialDriver::reopenPort() {
  if (!use_physical_serial_) {
    return;
  }
  RCLCPP_WARN(get_logger(), "Attempting to reopen port");
  try {
    if (serial_driver_->port()->is_open()) {
      serial_driver_->port()->close();
    }
    serial_driver_->port()->open();
    RCLCPP_INFO(get_logger(), "Successfully reopened port");
  } catch (const std::exception &ex) {
    RCLCPP_ERROR(get_logger(), "Error while reopening port: %s", ex.what());
    if (rclcpp::ok()) {
      rclcpp::sleep_for(std::chrono::seconds(1));
      reopenPort();
    }
  }
}

void RMSerialDriver::setParam(const rclcpp::Parameter &param) {
  rclcpp::AsyncParametersClient::SharedPtr front_client, rear_client;

  if (detector_type_ == "openvino") {
    front_client = openvino_param_client_;
    rear_client = rear_openvino_param_client_;
  } else if (detector_type_ == "opencv") {
    front_client = detector_param_client_;
    rear_client = rear_detector_param_client_;
  } else {
    RCLCPP_ERROR(get_logger(), "Unknown detector type: %s",
                 detector_type_.c_str());
    return;
  }

  // Set front detector
  if (front_client->service_is_ready()) {
    front_client->set_parameters(
        {param}, [this](const ResultFuturePtr &results) {
          for (const auto &result : results.get()) {
            if (!result.successful) {
              RCLCPP_ERROR(get_logger(), "Failed to set parameter on front: %s",
                           result.reason.c_str());
              return;
            }
          }
          front_color_set_ = true;
          initial_set_param_ = true;
          RCLCPP_INFO(get_logger(), "Front detector color set to %d",
                      previous_receive_color_);
        });
  } else {
    RCLCPP_WARN(get_logger(),
                "Front %s detector service not ready, will retry",
                detector_type_.c_str());
  }

  // Set rear detector (only in dual camera mode)
  if (dual_camera_) {
    if (rear_client->service_is_ready()) {
      rear_client->set_parameters(
          {param}, [this](const ResultFuturePtr &results) {
            for (const auto &result : results.get()) {
              if (!result.successful) {
                RCLCPP_ERROR(get_logger(), "Failed to set parameter on rear: %s",
                             result.reason.c_str());
                return;
              }
            }
            rear_color_set_ = true;
            RCLCPP_INFO(get_logger(), "Rear detector color set to %d",
                        previous_receive_color_);
          });
    } else {
      RCLCPP_WARN(get_logger(),
                  "Rear %s detector service not ready, will retry",
                  detector_type_.c_str());
    }
  }

  // Set rune detector (inverted color: we detect our own color rune)
  uint8_t rune_color = (previous_receive_color_ == 0) ? 1 : 0;
  rclcpp::Parameter rune_param("detect_color", static_cast<int>(rune_color));
  if (rune_detector_param_client_->service_is_ready()) {
    rune_detector_param_client_->set_parameters(
        {rune_param}, [this, rune_color](const ResultFuturePtr &results) {
          for (const auto &result : results.get()) {
            if (!result.successful) {
              RCLCPP_ERROR(get_logger(),
                           "Failed to set parameter on rune_detector: %s",
                           result.reason.c_str());
              return;
            }
          }
          rune_color_set_ = true;
          RCLCPP_INFO(get_logger(), "Rune detector color set to %d (inverted)",
                      rune_color);
        });
  } else {
    RCLCPP_WARN(get_logger(),
                "Rune detector service not ready, will retry");
  }
}

void RMSerialDriver::retrySetColor() {
  // Nothing to retry if we haven't received any color yet
  if (!initial_set_param_ && previous_receive_color_ == 0) {
    return;
  }

  // All set successfully - stop the timer
  if (front_color_set_ && rear_color_set_ && rune_color_set_) {
    color_retry_timer_->cancel();
    RCLCPP_INFO(get_logger(),
                "All detectors have detect_color set, stopping retry timer");
    return;
  }

  rclcpp::Parameter param("detect_color",
                          static_cast<int>(previous_receive_color_));

  rclcpp::AsyncParametersClient::SharedPtr front_client, rear_client;
  if (detector_type_ == "openvino") {
    front_client = openvino_param_client_;
    rear_client = rear_openvino_param_client_;
  } else if (detector_type_ == "opencv") {
    front_client = detector_param_client_;
    rear_client = rear_detector_param_client_;
  } else {
    return;
  }

  if (!front_color_set_ && front_client->service_is_ready()) {
    RCLCPP_INFO(get_logger(), "Retrying detect_color set for front detector");
    front_client->set_parameters(
        {param}, [this](const ResultFuturePtr &results) {
          for (const auto &result : results.get()) {
            if (!result.successful) {
              RCLCPP_ERROR(get_logger(),
                           "Retry failed for front detector: %s",
                           result.reason.c_str());
              return;
            }
          }
          front_color_set_ = true;
          initial_set_param_ = true;
          RCLCPP_INFO(get_logger(),
                      "Front detector color set to %d (retry success)",
                      previous_receive_color_);
        });
  }

  if (dual_camera_ && !rear_color_set_ && rear_client->service_is_ready()) {
    RCLCPP_INFO(get_logger(), "Retrying detect_color set for rear detector");
    rear_client->set_parameters(
        {param}, [this](const ResultFuturePtr &results) {
          for (const auto &result : results.get()) {
            if (!result.successful) {
              RCLCPP_ERROR(get_logger(),
                           "Retry failed for rear detector: %s",
                           result.reason.c_str());
              return;
            }
          }
          rear_color_set_ = true;
          RCLCPP_INFO(get_logger(),
                      "Rear detector color set to %d (retry success)",
                      previous_receive_color_);
        });
  }

  // Retry rune detector (inverted color)
  if (!rune_color_set_ && rune_detector_param_client_->service_is_ready()) {
    uint8_t rune_color = (previous_receive_color_ == 0) ? 1 : 0;
    rclcpp::Parameter rune_param("detect_color",
                                 static_cast<int>(rune_color));
    RCLCPP_INFO(get_logger(), "Retrying detect_color set for rune detector");
    rune_detector_param_client_->set_parameters(
        {rune_param}, [this, rune_color](const ResultFuturePtr &results) {
          for (const auto &result : results.get()) {
            if (!result.successful) {
              RCLCPP_ERROR(get_logger(),
                           "Retry failed for rune detector: %s",
                           result.reason.c_str());
              return;
            }
          }
          rune_color_set_ = true;
          RCLCPP_INFO(get_logger(),
                      "Rune detector color set to %d (retry success, inverted)",
                      rune_color);
        });
  }
}

void RMSerialDriver::resetTracker() {
  if (!reset_tracker_client_->service_is_ready()) {
    RCLCPP_WARN(get_logger(), "Service not ready, skipping tracker reset");
    return;
  }

  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  reset_tracker_client_->async_send_request(request);
  RCLCPP_INFO(get_logger(), "Reset tracker!");
}

void RMSerialDriver::resetRearHandoff() {
  rear_handoff_state_ = RearHandoffState::IDLE;
  rear_candidate_id_.clear();
  rear_candidate_type_.clear();
  rear_candidate_rel_yaw_ = 0.0;
  rear_candidate_confirm_count_ = 0;
  rear_locked_id_.clear();
  rear_locked_type_.clear();
  rear_handoff_yaw_ = 0.0;
}

} // namespace rm_serial_driver

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable
// when its library is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm_serial_driver::RMSerialDriver)
