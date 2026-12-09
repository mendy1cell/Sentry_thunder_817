// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include "sentry_hardware_bridge/hardware_bridge_node.hpp"

#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <variant>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "runtime_config_numeric.hpp"
#include "sentry_hardware_bridge/runtime_config.hpp"
#include "sentry_hardware_bridge/transport.hpp"

namespace sentry_hardware_bridge {
namespace {

RuntimeConfig runtime_config(rclcpp::Node &node) {
  const auto mode = node.declare_parameter<std::string>("mode", "");
  const auto result = [&node, &mode]() -> RuntimeConfigResult {
    if (mode == "bench_loopback") {
      const auto device =
          node.declare_parameter<std::string>("device_path", "");
      const auto watchdog =
          node.declare_parameter<double>("watchdog_timeout", 0.0);
      const auto linear = node.declare_parameter<double>("linear_limit", 0.0);
      const auto angular = node.declare_parameter<double>("angular_limit", 0.0);
      return make_bench_config({device, watchdog, linear, angular});
    }
    if (mode == "hardware_smoke") {
      const auto profile =
          node.declare_parameter<std::string>("profile_path", "");
      return load_hardware_config(profile);
    }
    return ConfigError{ConfigErrorCode::unsupported_mode, "mode"};
  }();
  if (std::holds_alternative<ConfigError>(result)) {
    const auto &configuration_error = std::get<ConfigError>(result);
    throw std::runtime_error("hardware bridge configuration rejected: " +
                             configuration_error.field);
  }
  return std::get<RuntimeConfig>(result);
}

diagnostic_msgs::msg::KeyValue value(std::string key, std::string content) {
  diagnostic_msgs::msg::KeyValue output;
  output.key = std::move(key);
  output.value = std::move(content);
  return output;
}

std::optional<ChassisTwist>
checked_command(const geometry_msgs::msg::Twist &message) {
  const auto linear_x = detail::checked_float(message.linear.x);
  const auto linear_y = detail::checked_float(message.linear.y);
  const auto linear_z = detail::checked_float(message.linear.z);
  const auto angular_x = detail::checked_float(message.angular.x);
  const auto angular_y = detail::checked_float(message.angular.y);
  const auto angular_z = detail::checked_float(message.angular.z);
  if (!linear_x || !linear_y || !linear_z || !angular_x || !angular_y ||
      !angular_z) {
    return std::nullopt;
  }
  return ChassisTwist{{*linear_x},  {*linear_y},  {*linear_z},
                      {*angular_x}, {*angular_y}, {*angular_z}};
}

// Same id vocabulary rm_serial_driver maps onto the frozen 3-bit field.
std::optional<std::uint8_t> protocol_target_id(const std::string &id) {
  static const std::unordered_map<std::string, std::uint8_t> ids{
      {"", 0U},   {"outpost", 0U}, {"1", 1U}, {"2", 2U}, {"3", 3U},
      {"4", 4U},  {"5", 5U},       {"guard", 6U}, {"base", 7U}};
  const auto found = ids.find(id);
  if (found == ids.end()) {
    return std::nullopt;
  }
  return found->second;
}

// Encoding-rejected representative used to route unmappable ROS input through
// the same typed-error stop path as any other rejected command.
VisionTarget rejected_vision_target() {
  return VisionTarget{false, false, 8U, 0U, {0.0F}, {0.0F}, {0.0F}, {0.0F},
                      {0.0F}, {0.0F}, {0.0F}, {0.0F}, {0.0F}, {0.0F},
                      {0.0F}, {0.0F}};
}

std::optional<VisionTarget>
checked_vision_target(const auto_aim_interfaces::msg::Target &message) {
  const auto id = protocol_target_id(message.id);
  if (!id || message.armors_num < 0 || message.armors_num > 7) {
    return std::nullopt;
  }
  const auto x = detail::checked_float(message.position.x);
  const auto y = detail::checked_float(message.position.y);
  const auto z = detail::checked_float(message.position.z);
  const auto yaw = detail::checked_float(message.yaw);
  const auto vx = detail::checked_float(message.velocity.x);
  const auto vy = detail::checked_float(message.velocity.y);
  const auto vz = detail::checked_float(message.velocity.z);
  const auto v_yaw = detail::checked_float(message.v_yaw);
  const auto r1 = detail::checked_float(message.radius_1);
  const auto r2 = detail::checked_float(message.radius_2);
  const auto dz = detail::checked_float(message.dz);
  const auto dz2 = detail::checked_float(message.dz2);
  if (!x || !y || !z || !yaw || !vx || !vy || !vz || !v_yaw || !r1 || !r2 ||
      !dz || !dz2) {
    return std::nullopt;
  }
  // allow_fire has no representation in auto_aim_interfaces/Target; the
  // bridge encodes the fail-closed value.
  return VisionTarget{message.tracking,
                      false,
                      *id,
                      static_cast<std::uint8_t>(message.armors_num),
                      {*x},
                      {*y},
                      {*z},
                      {*yaw},
                      {*vx},
                      {*vy},
                      {*vz},
                      {*v_yaw},
                      {*r1},
                      {*r2},
                      {*dz},
                      {*dz2}};
}

std::optional<RuneCommand>
checked_rune_command(const auto_aim_interfaces::msg::GimbalCmd &message) {
  const auto yaw = detail::checked_float(message.yaw);
  const auto pitch = detail::checked_float(message.pitch);
  const auto yaw_diff = detail::checked_float(message.yaw_diff);
  const auto pitch_diff = detail::checked_float(message.pitch_diff);
  const auto distance = detail::checked_float(message.distance);
  if (!yaw || !pitch || !yaw_diff || !pitch_diff || !distance) {
    return std::nullopt;
  }
  return RuneCommand{{*yaw},
                     {*pitch},
                     {*yaw_diff},
                     {*pitch_diff},
                     {*distance},
                     message.fire_advice};
}

} // namespace

HardwareBridgeNode::HardwareBridgeNode(const rclcpp::NodeOptions &options)
    : Node("hardware_bridge", options) {
  auto base_config = runtime_config(*this);
  timestamp_offset_ = declare_parameter<double>("timestamp_offset", 0.0);

  // Optional compensation for the MCU firmware's chassis conventions (see chassis_calibration.hpp).
  // Identity by default; both are explicit opt-in and must go back to 1.0 / 0.0 once the firmware is fixed.
  calibration_.linear_gain = declare_parameter<double>("chassis_linear_gain", 1.0);
  calibration_.rotation_rad =
      declare_parameter<double>("chassis_axis_rotation_deg", 0.0) * M_PI / 180.0;
  if (!valid(calibration_)) {
    throw std::runtime_error(
        "hardware bridge configuration rejected: chassis_linear_gain must be in [0.1, 6] "
        "and chassis_axis_rotation_deg in [-180, 180]");
  }
  const auto &lim = base_config.command_limits;
  RuntimeConfig config{
      base_config.mode,
      base_config.device_path,
      base_config.watchdog_timeout,
      CommandLimits{scaled(lim.linear_x, calibration_.linear_gain),
                    scaled(lim.linear_y, calibration_.linear_gain),
                    scaled(lim.linear_z, calibration_.linear_gain), lim.angular_x,
                    lim.angular_y, lim.angular_z},
      base_config.schema_version,
      base_config.identity};
  if (!calibration_.is_identity()) {
    RCLCPP_WARN(get_logger(),
                "chassis calibration ACTIVE: linear gain %.2f, axis rotation %.1f deg. This compensates "
                "the firmware (0.2x auto-mode scale, vx=left/vy=back axes). Reset to 1.0 / 0.0 after "
                "the firmware is fixed, or the car will move 5x too fast / sideways.",
                calibration_.linear_gain, calibration_.rotation_rad * 180.0 / M_PI);
  }
  auto opened = open_posix_serial(config);
  if (std::holds_alternative<TransportError>(opened)) {
    throw std::runtime_error("hardware bridge serial open rejected");
  }
  auto transport = std::move(std::get<std::unique_ptr<FrameTransport>>(opened));
  const bool twist_spin_control = declare_parameter<bool>("twist_spin_control", false);
  core_ = std::make_unique<BridgeCore>(std::move(config), std::move(transport),
                                       twist_spin_control);
  if (declare_parameter<bool>("shm_enable", true)) {
    ShmLinkConfig shm_config;
    shm_config.b2v_name =
        declare_parameter<std::string>("shm_b2v_name", shm_config.b2v_name);
    shm_config.v2b_name =
        declare_parameter<std::string>("shm_v2b_name", shm_config.v2b_name);
    std::string shm_error;
    shm_link_ = ShmVisionLink::create(shm_config, shm_error);
    if (shm_link_) {
      RCLCPP_INFO(get_logger(), "shm vision link ready: %s (b2v) %s (v2b)",
                  shm_config.b2v_name.c_str(), shm_config.v2b_name.c_str());
    } else {
      RCLCPP_ERROR(get_logger(),
                   "shm vision link disabled, bridge continues without it: %s",
                   shm_error.c_str());
    }
  }
  core_->set_packet_observer([this](const Packet &packet) {
    publish_uplink(packet);
    if (shm_link_) {
      shm_link_->on_packet(packet);
    }
  });
  if (!core_->start(std::chrono::steady_clock::now())) {
    throw std::runtime_error("hardware bridge startup zero failed");
  }

  diagnostics_publisher_ =
      create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
          "/diagnostics", rclcpp::QoS(10).reliable());
  vision_state_publisher_ =
      create_publisher<auto_aim_interfaces::msg::VisionState>(
          "/vision_state", rclcpp::QoS(10));
  gimbal_state_publisher_ =
      create_publisher<auto_aim_interfaces::msg::GimbalState>(
          "/gimbal_state", rclcpp::QoS(10));
  all_robot_hp_publisher_ =
      create_publisher<rm_decision_interfaces::msg::AllRobotHP>(
          "/all_robot_hp", rclcpp::QoS(3));
  robot_status_publisher_ =
      create_publisher<rm_decision_interfaces::msg::RobotStatus>(
          "/robot_status", rclcpp::QoS(10));
  game_status_publisher_ =
      create_publisher<rm_decision_interfaces::msg::GameStatus>(
          "/game_status", rclcpp::QoS(1));
  // 0x5F wheel-odometry switch. Off by default: nothing is published and the
  // frame is decoded and dropped. Consumers (small_point_lio use_wheel_odom,
  // AutoAim) decide separately whether to use it.
  if (declare_parameter<bool>("publish_wheel_odom", false)) {
    wheel_odom_publisher_ = create_publisher<WheelOdomMsg>(
        "/chassis/wheel_odom", rclcpp::QoS(10).reliable());
  }
  aiming_point_publisher_ =
      create_publisher<visualization_msgs::msg::Marker>("/aiming_point",
                                                        rclcpp::QoS(10));
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions subscription_options;
  subscription_options.callback_group = callback_group_;
  command_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "/control/chassis_cmd_vel", rclcpp::QoS(10).reliable(),
      [this](const geometry_msgs::msg::Twist &message) {
        command_callback(message);
      },
      subscription_options);
  vision_target_subscription_ =
      create_subscription<auto_aim_interfaces::msg::Target>(
          "/tracker/target", rclcpp::SensorDataQoS(),
          [this](const auto_aim_interfaces::msg::Target &message,
                 const rclcpp::MessageInfo &info) {
            vision_target_callback(message, info);
          },
          subscription_options);
  rune_command_subscription_ =
      create_subscription<auto_aim_interfaces::msg::GimbalCmd>(
          "/rune_solver/cmd_gimbal", rclcpp::SensorDataQoS(),
          [this](const auto_aim_interfaces::msg::GimbalCmd &message) {
            rune_command_callback(message);
          },
          subscription_options);
  robot_control_subscription_ =
      create_subscription<rm_decision_interfaces::msg::RobotControl>(
          "/robot_control", rclcpp::QoS(rclcpp::KeepLast(1)),
          [this](const rm_decision_interfaces::msg::RobotControl &message) {
            robot_control_callback(message);
          },
          subscription_options);
  // Empty (default) = do not publish the shm selected target to ROS. When set
  // (e.g. "/tracker/target" for the decision's target_adapter) make sure no
  // other node publishes that topic.
  const auto selected_topic =
      declare_parameter<std::string>("shm_publish_selected_target_topic", "");
  if (shm_link_ && !selected_topic.empty()) {
    shm_target_publisher_ =
        create_publisher<auto_aim_interfaces::msg::Target>(
            selected_topic, rclcpp::SensorDataQoS());
  }
  timer_ = create_wall_timer(
      std::chrono::milliseconds(5), [this]() { timer_callback(); },
      callback_group_);
  last_diagnostics_ = std::chrono::steady_clock::now();
  RCLCPP_INFO(get_logger(), "hardware bridge active");
}

HardwareBridgeNode::~HardwareBridgeNode() {
  if (core_) {
    core_->shutdown();
  }
}

BridgeSnapshot HardwareBridgeNode::bridge_snapshot() const {
  return core_->snapshot();
}

void HardwareBridgeNode::command_callback(
    const geometry_msgs::msg::Twist &message) {
  const auto command = checked_command(message);
  if (command) {
    core_->handle_command(calibrate(*command, calibration_),
                          std::chrono::steady_clock::now());
  } else {
    const auto invalid = std::numeric_limits<float>::quiet_NaN();
    core_->handle_command(
        ChassisTwist{{invalid}, {0.0F}, {0.0F}, {0.0F}, {0.0F}, {0.0F}},
        std::chrono::steady_clock::now());
  }
  log_stop_transition(core_->snapshot());
}

void HardwareBridgeNode::vision_target_callback(
    const auto_aim_interfaces::msg::Target &message,
    const rclcpp::MessageInfo &info) {
  // The shm selected target may be published on this very topic; never feed
  // the bridge's own publication back into the 0xA5 path.
  if (shm_target_publisher_) {
    const auto own = shm_target_publisher_->get_gid();
    const auto &from = info.get_rmw_message_info().publisher_gid;
    if (std::memcmp(own.data, from.data, sizeof(own.data)) == 0) {
      return;
    }
  }
  const auto command = checked_vision_target(message);
  core_->handle_vision_target(command ? *command : rejected_vision_target(),
                              std::chrono::steady_clock::now());
  log_stop_transition(core_->snapshot());
}

void HardwareBridgeNode::rune_command_callback(
    const auto_aim_interfaces::msg::GimbalCmd &message) {
  const auto command = checked_rune_command(message);
  if (command) {
    core_->handle_rune_command(*command, std::chrono::steady_clock::now());
  } else {
    const auto invalid = std::numeric_limits<float>::quiet_NaN();
    core_->handle_rune_command(
        RuneCommand{{invalid}, {0.0F}, {0.0F}, {0.0F}, {0.0F}, false},
        std::chrono::steady_clock::now());
  }
  log_stop_transition(core_->snapshot());
}

void HardwareBridgeNode::robot_control_callback(
    const rm_decision_interfaces::msg::RobotControl &message) {
  const auto spin = detail::checked_float(message.chassis_spin_vel);
  const auto gaze_yaw = detail::checked_float(message.gaze_yaw_world);
  const auto sector_span = detail::checked_float(message.sector_half_span);
  if (spin && gaze_yaw && sector_span) {
    // stop_gimbal_scan is deprecated: the v2 firmware has no "stop scan"
    // state, so only gimbal_mode (default 0 = auto patrol) is forwarded.
    core_->handle_robot_control(
        RobotControl{message.gimbal_mode, {*spin}, message.chassis_spin_mode,
                     {*gaze_yaw}, {*sector_span}},
        std::chrono::steady_clock::now());
  } else {
    const auto invalid = std::numeric_limits<float>::quiet_NaN();
    core_->handle_robot_control(
        RobotControl{0U, {invalid}, 0U, {0.0F}, {0.0F}},
        std::chrono::steady_clock::now());
  }
  log_stop_transition(core_->snapshot());
}

void HardwareBridgeNode::publish_uplink(const Packet &packet) {
  const auto stamp = now();
  if (const auto *vision = std::get_if<VisionState>(&packet)) {
    auto_aim_interfaces::msg::VisionState message;
    message.header.stamp = stamp;
    message.header.frame_id = "odom";
    message.detect_color =
        vision->detect_color == DetectColor::blue ? 1U : 0U;
    message.reset_tracker = vision->reset_tracker;
    message.rune_enable = vision->rune_enable;
    message.roll = vision->roll.value;
    message.pitch = vision->pitch.value;
    message.yaw = vision->yaw.value;
    message.aim_x = vision->aim_x.value;
    message.aim_y = vision->aim_y.value;
    message.aim_z = vision->aim_z.value;
    vision_state_publisher_->publish(message);

    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp =
        stamp + rclcpp::Duration::from_seconds(timestamp_offset_);
    transform.header.frame_id = "odom";
    transform.child_frame_id = "gimbal_link";
    tf2::Quaternion rotation;
    rotation.setRPY(vision->roll.value, vision->pitch.value, vision->yaw.value);
    transform.transform.rotation = tf2::toMsg(rotation);
    tf_broadcaster_->sendTransform(transform);

    if (std::abs(vision->aim_x.value) > 0.01F) {
      visualization_msgs::msg::Marker marker;
      marker.header.stamp = stamp;
      marker.header.frame_id = "odom";
      marker.ns = "aiming_point";
      marker.type = visualization_msgs::msg::Marker::SPHERE;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.scale.x = marker.scale.y = marker.scale.z = 0.12;
      marker.color.r = 1.0;
      marker.color.g = 1.0;
      marker.color.b = 1.0;
      marker.color.a = 1.0;
      marker.lifetime = rclcpp::Duration::from_seconds(0.1);
      marker.pose.position.x = vision->aim_x.value;
      marker.pose.position.y = vision->aim_y.value;
      marker.pose.position.z = vision->aim_z.value;
      aiming_point_publisher_->publish(marker);
    }
    return;
  }
  if (const auto *gimbal = std::get_if<GimbalState>(&packet)) {
    auto_aim_interfaces::msg::GimbalState message;
    message.header.stamp = stamp;
    message.header.frame_id = "odom";
    message.small_yaw_ready = gimbal->small_yaw_ready;
    message.roll = gimbal->roll.value;
    message.pitch = gimbal->pitch.value;
    message.small_yaw_abs = gimbal->small_yaw_abs.value;
    message.big_yaw_abs = gimbal->big_yaw_abs.value;
    message.small_yaw_rel = gimbal->small_yaw_rel.value;
    gimbal_state_publisher_->publish(message);
    return;
  }
  if (const auto *hp = std::get_if<AllRobotHp>(&packet)) {
    rm_decision_interfaces::msg::AllRobotHP message;
    message.red_1_robot_hp = hp->red_1_robot_hp;
    message.red_2_robot_hp = hp->red_2_robot_hp;
    message.red_3_robot_hp = hp->red_3_robot_hp;
    message.red_4_robot_hp = hp->red_4_robot_hp;
    message.red_5_robot_hp = hp->red_5_robot_hp;
    message.red_7_robot_hp = hp->red_7_robot_hp;
    message.red_outpost_hp = hp->red_outpost_hp;
    message.red_base_hp = hp->red_base_hp;
    message.blue_1_robot_hp = hp->blue_1_robot_hp;
    message.blue_2_robot_hp = hp->blue_2_robot_hp;
    message.blue_3_robot_hp = hp->blue_3_robot_hp;
    message.blue_4_robot_hp = hp->blue_4_robot_hp;
    message.blue_5_robot_hp = hp->blue_5_robot_hp;
    message.blue_7_robot_hp = hp->blue_7_robot_hp;
    message.blue_outpost_hp = hp->blue_outpost_hp;
    message.blue_base_hp = hp->blue_base_hp;
    all_robot_hp_publisher_->publish(message);
    return;
  }
  if (const auto *game = std::get_if<GameStatus>(&packet)) {
    rm_decision_interfaces::msg::GameStatus message;
    message.game_progress = game->game_progress;
    message.stage_remain_time = game->stage_remain_time_seconds;
    game_status_publisher_->publish(message);
    return;
  }
  if (const auto *robot = std::get_if<RobotStatus>(&packet)) {
    rm_decision_interfaces::msg::RobotStatus message;
    message.robot_id = robot->robot_id;
    message.current_hp = robot->current_hp;
    message.shooter_heat = robot->shooter_heat;
    message.team_color = robot->team_color == TeamColor::blue;
    message.is_attacked = robot->is_attacked;
    robot_status_publisher_->publish(message);
    return;
  }
  if (const auto *odom = std::get_if<ChassisOdom>(&packet)) {
    if (!wheel_odom_publisher_) {
      return;  // switch off: 0x5F decoded and dropped
    }
    constexpr std::uint8_t kPowerLimit = 1U << 0U;
    constexpr std::uint8_t kBrake = 1U << 1U;
    constexpr std::uint8_t kOdomValid = 1U << 3U;
    constexpr std::uint8_t kUplinkOnline = 1U << 7U;
    double linear_cov = 0.0025;
    if ((odom->status_flags & kOdomValid) == 0U ||
        (odom->status_flags & kUplinkOnline) == 0U) {
      linear_cov = 1e6;
    } else if ((odom->status_flags & (kPowerLimit | kBrake)) != 0U) {
      linear_cov = 0.04;
    }
    WheelOdomMsg wheel_odom;
    wheel_odom.header.stamp = stamp;
    wheel_odom.header.frame_id = "base_link";
    wheel_odom.twist.twist.linear.x = odom->linear_x.value;
    wheel_odom.twist.twist.linear.y = odom->linear_y.value;
    // angular_z is the chassis spin rate, not a base_link yaw rate: never fused.
    wheel_odom.twist.twist.angular.z = 0.0;
    wheel_odom.twist.covariance[0] = linear_cov;
    wheel_odom.twist.covariance[7] = linear_cov;
    wheel_odom.twist.covariance[35] = 1e6;
    wheel_odom_publisher_->publish(wheel_odom);
  }
  // RefereeSelfExt / AllyPosition / FieldEvent (0x60..0x62) are decoded for
  // framing and CRC only; this fallback stack does not publish them.
}

void HardwareBridgeNode::timer_callback() {
  const auto now = std::chrono::steady_clock::now();
  core_->tick(now);
  if (shm_link_) {
    shm_link_->poll(*core_, now, core_->snapshot().state == BridgeState::active);
    publish_shm_selected_target();
  }
  const auto snapshot = core_->snapshot();
  log_stop_transition(snapshot);
  if (snapshot.state == BridgeState::stopped) {
    // Latched stop diagnostics: publish the transition immediately, then at
    // most 1 Hz — never once per 5 ms tick.
    if (stop_diagnostics_published_ &&
        now - last_diagnostics_ < std::chrono::milliseconds(1000)) {
      return;
    }
    publish_diagnostics(snapshot);
    last_diagnostics_ = now;
    stop_diagnostics_published_ = true;
    return;
  }
  if (now - last_diagnostics_ >= std::chrono::milliseconds(100)) {
    publish_diagnostics(snapshot);
    last_diagnostics_ = now;
  }
}

void HardwareBridgeNode::publish_shm_selected_target() {
  if (!shm_target_publisher_) {
    return;
  }
  const auto selected = shm_link_->take_selected_target();
  if (!selected) {
    return;
  }
  static const char *const kIds[8] = {"outpost", "1", "2", "3",
                                      "4",       "5", "guard", "base"};
  auto_aim_interfaces::msg::Target message;
  message.header.stamp = now();
  message.header.frame_id = "odom";
  message.tracking = selected->tracking != 0U;
  message.id = message.tracking ? kIds[selected->id & 7U] : "";
  message.armors_num = selected->armors_num;
  message.position.x = selected->state[0];
  message.position.y = selected->state[1];
  message.position.z = selected->state[2];
  message.yaw = selected->state[3];
  message.velocity.x = selected->state[4];
  message.velocity.y = selected->state[5];
  message.velocity.z = selected->state[6];
  message.v_yaw = selected->state[7];
  message.radius_1 = selected->state[8];
  message.radius_2 = selected->state[9];
  message.dz = selected->state[10];
  message.dz2 = selected->state[11];
  shm_target_publisher_->publish(message);
}

void HardwareBridgeNode::publish_diagnostics(const BridgeSnapshot &snapshot) {
  diagnostic_msgs::msg::DiagnosticArray message;
  message.header.stamp = now();
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "hardware_bridge";
  status.hardware_id = "sentry_mcu";
  if (snapshot.state != BridgeState::active) {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    status.message = "stopped";
  } else if (snapshot.watchdog_expired) {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    status.message = "active, chassis command watchdog expired (zero sent)";
  } else {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = "active";
  }
  status.values = {
      value("link_status",
            snapshot.state == BridgeState::active ? "active" : "closed"),
      value("codec_status",
            snapshot.parser.malformed_frames == 0U ? "ok" : "errors_observed"),
      value("watchdog_status",
            snapshot.watchdog_expired ? "expired_idle" : "armed"),
      value("watchdog_trips", std::to_string(snapshot.bridge.watchdog_trips)),
      value("referee_publication", "rm_decision_interfaces"),
      value("rx_frames", std::to_string(snapshot.parser.rx_frames)),
      value("malformed_frames",
            std::to_string(snapshot.parser.malformed_frames)),
      value("unknown_bytes", std::to_string(snapshot.parser.unknown_bytes)),
      value("tx_echoes", std::to_string(snapshot.parser.tx_echoes)),
      value("truncated_frames",
            std::to_string(snapshot.parser.truncated_frames)),
      value("command_frames", std::to_string(snapshot.bridge.command_frames)),
      value("safety_zero_attempts",
            std::to_string(snapshot.bridge.safety_zero_attempts)),
      value("hp_unavailable", std::to_string(snapshot.bridge.hp_unavailable))};
  message.status.push_back(std::move(status));
  diagnostics_publisher_->publish(message);
}

void HardwareBridgeNode::log_stop_transition(const BridgeSnapshot &snapshot) {
  if (snapshot.watchdog_expired && !watchdog_logged_) {
    RCLCPP_WARN(get_logger(),
                "chassis command watchdog expired: sent zero twist, link kept "
                "open and will resume on the next command (trips=%lu)",
                static_cast<unsigned long>(snapshot.bridge.watchdog_trips));
    watchdog_logged_ = true;
  } else if (!snapshot.watchdog_expired && watchdog_logged_) {
    RCLCPP_INFO(get_logger(), "chassis command stream resumed");
    watchdog_logged_ = false;
  }
  if (snapshot.state == BridgeState::stopped && !stop_logged_) {
    RCLCPP_ERROR(get_logger(), "hardware bridge permanently stopped reason=%u",
                 static_cast<unsigned int>(snapshot.stop_reason));
    stop_logged_ = true;
  }
}

} // namespace sentry_hardware_bridge
