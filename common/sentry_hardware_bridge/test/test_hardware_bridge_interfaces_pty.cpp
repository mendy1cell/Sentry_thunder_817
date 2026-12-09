// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <memory>
#include <poll.h>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include <auto_aim_interfaces/msg/gimbal_cmd.hpp>
#include <auto_aim_interfaces/msg/gimbal_state.hpp>
#include <auto_aim_interfaces/msg/target.hpp>
#include <auto_aim_interfaces/msg/vision_state.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <gtest/gtest.h>
#include <pty.h>
#include <rclcpp/rclcpp.hpp>
#include <rm_decision_interfaces/msg/all_robot_hp.hpp>
#include <rm_decision_interfaces/msg/game_status.hpp>
#include <rm_decision_interfaces/msg/robot_control.hpp>
#include <rm_decision_interfaces/msg/robot_status.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_msgs/msg/tf_message.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "sentry_hardware_bridge/crc.hpp"
#include "sentry_hardware_bridge/hardware_bridge_node.hpp"

namespace {
using namespace std::chrono_literals;

struct PtyPair {
  int master{-1};
  int slave{-1};
  std::string path;
  PtyPair() {
    std::array<char, 128> name{};
    if (::openpty(&master, &slave, name.data(), nullptr, nullptr) == 0) {
      path = name.data();
    }
  }
  ~PtyPair() {
    if (master >= 0) {
      ::close(master);
    }
    if (slave >= 0) {
      ::close(slave);
    }
  }
};

std::vector<std::uint8_t> read_bytes(const int descriptor,
                                     const std::chrono::milliseconds timeout) {
  pollfd event{descriptor, POLLIN, 0};
  if (::poll(&event, 1, static_cast<int>(timeout.count())) <= 0) {
    return {};
  }
  std::array<std::uint8_t, 256> bytes{};
  const auto count = ::read(descriptor, bytes.data(), bytes.size());
  if (count <= 0) {
    return {};
  }
  return {bytes.begin(), bytes.begin() + count};
}

// Accumulates PTY reads until exactly `length` bytes arrive or the deadline
// passes; returns the concatenation (shorter than `length` on timeout).
std::vector<std::uint8_t> read_exact(const int descriptor,
                                     const std::size_t length,
                                     const std::chrono::milliseconds timeout) {
  std::vector<std::uint8_t> collected;
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (collected.size() < length &&
         std::chrono::steady_clock::now() < deadline) {
    const auto chunk =
        read_bytes(descriptor, std::chrono::duration_cast<std::chrono::milliseconds>(
                                   deadline - std::chrono::steady_clock::now()));
    collected.insert(collected.end(), chunk.begin(), chunk.end());
  }
  return collected;
}

std::vector<std::uint8_t> fixtures() {
  std::ifstream input(SENTRY_TEST_FIXTURE_PATH, std::ios::binary);
  return {std::istreambuf_iterator<char>(input),
          std::istreambuf_iterator<char>()};
}

std::vector<std::uint8_t> fixture_slice(const std::size_t offset,
                                        const std::size_t length) {
  const auto bytes = fixtures();
  return {bytes.begin() + static_cast<std::ptrdiff_t>(offset),
          bytes.begin() + static_cast<std::ptrdiff_t>(offset + length)};
}

rclcpp::NodeOptions options(const PtyPair &pty, const double watchdog) {
  return rclcpp::NodeOptions().parameter_overrides(
      {rclcpp::Parameter("mode", "bench_loopback"),
       rclcpp::Parameter("device_path", pty.path),
       rclcpp::Parameter("watchdog_timeout", watchdog),
       rclcpp::Parameter("linear_limit", 0.4),
       rclcpp::Parameter("angular_limit", 0.8)});
}

void spin_for(rclcpp::executors::SingleThreadedExecutor &executor,
              const std::chrono::milliseconds duration) {
  const auto deadline = std::chrono::steady_clock::now() + duration;
  while (std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(1ms);
  }
}

auto_aim_interfaces::msg::Target golden_target() {
  auto_aim_interfaces::msg::Target message;
  message.tracking = true;
  message.id = "guard";
  message.armors_num = 4;
  message.position.x = 1.0;
  message.position.y = 2.0;
  message.position.z = 3.0;
  message.yaw = 4.0;
  message.velocity.x = 5.0;
  message.velocity.y = 6.0;
  message.velocity.z = 7.0;
  message.v_yaw = 8.0;
  message.radius_1 = 9.0;
  message.radius_2 = 10.0;
  message.dz = 11.0;
  message.dz2 = 12.0;
  return message;
}

class HardwareBridgeInterfacesPty : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(HardwareBridgeInterfacesPty, EncodesDownlinkPacketsByteExactFromTopics) {
  // Given: a ROS bridge on a real PTY and publishers on the three vision
  // downlink command topics.
  PtyPair pty;
  ASSERT_GE(pty.master, 0);
  auto bridge = std::make_shared<sentry_hardware_bridge::HardwareBridgeNode>(
      options(pty, 1.0));
  auto source = std::make_shared<rclcpp::Node>("test_downlink_source");
  auto target_pub = source->create_publisher<auto_aim_interfaces::msg::Target>(
      "/tracker/target", rclcpp::SensorDataQoS());
  auto gimbal_pub =
      source->create_publisher<auto_aim_interfaces::msg::GimbalCmd>(
          "/rune_solver/cmd_gimbal", rclcpp::SensorDataQoS());
  auto control_pub =
      source->create_publisher<rm_decision_interfaces::msg::RobotControl>(
          "/robot_control", rclcpp::QoS(rclcpp::KeepLast(1)));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);
  executor.add_node(source);
  EXPECT_EQ(read_exact(pty.master, 27U, 200ms).size(), 27U)
      << "startup zero frame missing";

  // When: one golden message is published per downlink topic.
  target_pub->publish(golden_target());
  spin_for(executor, 100ms);
  const auto vision_frame = read_exact(pty.master, 52U, 200ms);
  auto_aim_interfaces::msg::GimbalCmd gimbal;
  gimbal.yaw = 1.25;
  gimbal.pitch = -2.5;
  gimbal.yaw_diff = 3.75;
  gimbal.pitch_diff = -4.5;
  gimbal.distance = 5.5;
  gimbal.fire_advice = true;
  gimbal_pub->publish(gimbal);
  spin_for(executor, 100ms);
  const auto rune_frame = read_exact(pty.master, 24U, 200ms);
  rm_decision_interfaces::msg::RobotControl control;
  control.gimbal_mode =
      rm_decision_interfaces::msg::RobotControl::GIMBAL_MODE_SECTOR_SCAN;
  control.chassis_spin_mode =
      rm_decision_interfaces::msg::RobotControl::CHASSIS_SPIN_MODE_CONSTANT;
  control.chassis_spin_vel = 2.5F;
  control.gaze_yaw_world = -1.25F;
  control.sector_half_span = 0.75F;
  control_pub->publish(control);
  spin_for(executor, 100ms);
  const auto control_frame = read_exact(pty.master, 16U, 200ms);

  // Then: each encoded frame matches the frozen golden fixture bytes exactly.
  EXPECT_EQ(vision_frame, fixture_slice(211U, 52U));
  EXPECT_EQ(rune_frame, fixture_slice(290U, 24U));
  EXPECT_EQ(control_frame, fixture_slice(314U, 16U));
  EXPECT_EQ(bridge->bridge_snapshot().state,
            sentry_hardware_bridge::BridgeState::active);
}

TEST_F(HardwareBridgeInterfacesPty, RejectsUnknownTargetIdWithZeroAndStop) {
  // Given: a bridge whose vision target id has no protocol mapping.
  PtyPair pty;
  ASSERT_GE(pty.master, 0);
  auto bridge = std::make_shared<sentry_hardware_bridge::HardwareBridgeNode>(
      options(pty, 1.0));
  auto source = std::make_shared<rclcpp::Node>("test_bad_target_source");
  auto target_pub = source->create_publisher<auto_aim_interfaces::msg::Target>(
      "/tracker/target", rclcpp::SensorDataQoS());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);
  executor.add_node(source);
  EXPECT_EQ(read_exact(pty.master, 27U, 200ms).size(), 27U);

  // When: an unmapped id reaches the bridge.
  auto message = golden_target();
  message.id = "not_a_robot_id";
  target_pub->publish(message);
  spin_for(executor, 100ms);

  // Then: one safety zero is written and the bridge is permanently stopped.
  EXPECT_EQ(read_exact(pty.master, 27U, 200ms),
            fixture_slice(330U, 27U));
  EXPECT_EQ(bridge->bridge_snapshot().state,
            sentry_hardware_bridge::BridgeState::stopped);
  EXPECT_EQ(bridge->bridge_snapshot().stop_reason,
            sentry_hardware_bridge::StopReason::rejected_command);
}

TEST_F(HardwareBridgeInterfacesPty, VisionTrafficDoesNotRefreshTheWatchdog) {
  // Given: a bridge whose only traffic is a vision target stream.
  PtyPair pty;
  ASSERT_GE(pty.master, 0);
  auto bridge = std::make_shared<sentry_hardware_bridge::HardwareBridgeNode>(
      options(pty, 0.15));
  auto source = std::make_shared<rclcpp::Node>("test_watchdog_source");
  auto target_pub = source->create_publisher<auto_aim_interfaces::msg::Target>(
      "/tracker/target", rclcpp::SensorDataQoS());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);
  executor.add_node(source);
  EXPECT_EQ(read_exact(pty.master, 27U, 200ms).size(), 27U);

  // When: vision targets keep arriving well past the chassis watchdog window.
  for (int i = 0; i < 6; ++i) {
    target_pub->publish(golden_target());
    spin_for(executor, 50ms);
  }
  const auto received = read_exact(pty.master, 1024U, 400ms);

  // Then: the chassis watchdog zero was written even though vision frames kept
  // flowing, and the bridge stays active (idle) instead of latching a stop.
  const auto zero = fixture_slice(330U, 27U);
  EXPECT_NE(std::search(received.begin(), received.end(), zero.begin(),
                        zero.end()),
            received.end());
  const auto snapshot = bridge->bridge_snapshot();
  EXPECT_EQ(snapshot.state, sentry_hardware_bridge::BridgeState::active);
  EXPECT_EQ(snapshot.stop_reason, sentry_hardware_bridge::StopReason::none);
  EXPECT_TRUE(snapshot.watchdog_expired);
}

TEST_F(HardwareBridgeInterfacesPty, RepublishesUplinkPacketsFieldByField) {
  // Given: a bridge whose PTY master can inject frozen uplink frames and a
  // subscriber node recording every uplink topic.
  PtyPair pty;
  ASSERT_GE(pty.master, 0);
  auto bridge = std::make_shared<sentry_hardware_bridge::HardwareBridgeNode>(
      options(pty, 1.0));
  auto sink = std::make_shared<rclcpp::Node>("test_uplink_sink");
  auto_aim_interfaces::msg::VisionState::SharedPtr vision;
  auto_aim_interfaces::msg::GimbalState::SharedPtr gimbal;
  rm_decision_interfaces::msg::AllRobotHP::SharedPtr hp;
  rm_decision_interfaces::msg::GameStatus::SharedPtr game;
  rm_decision_interfaces::msg::RobotStatus::SharedPtr robot;
  tf2_msgs::msg::TFMessage::SharedPtr tf;
  visualization_msgs::msg::Marker::SharedPtr marker;
  auto vision_sub = sink->create_subscription<auto_aim_interfaces::msg::VisionState>(
      "/vision_state", rclcpp::QoS(10),
      [&vision](auto_aim_interfaces::msg::VisionState::SharedPtr message) {
        vision = std::move(message);
      });
  auto gimbal_sub = sink->create_subscription<auto_aim_interfaces::msg::GimbalState>(
      "/gimbal_state", rclcpp::QoS(10),
      [&gimbal](auto_aim_interfaces::msg::GimbalState::SharedPtr message) {
        gimbal = std::move(message);
      });
  auto hp_sub = sink->create_subscription<rm_decision_interfaces::msg::AllRobotHP>(
      "/all_robot_hp", rclcpp::QoS(3),
      [&hp](rm_decision_interfaces::msg::AllRobotHP::SharedPtr message) {
        hp = std::move(message);
      });
  auto game_sub = sink->create_subscription<rm_decision_interfaces::msg::GameStatus>(
      "/game_status", rclcpp::QoS(1),
      [&game](rm_decision_interfaces::msg::GameStatus::SharedPtr message) {
        game = std::move(message);
      });
  auto robot_sub = sink->create_subscription<rm_decision_interfaces::msg::RobotStatus>(
      "/robot_status", rclcpp::QoS(10),
      [&robot](rm_decision_interfaces::msg::RobotStatus::SharedPtr message) {
        robot = std::move(message);
      });
  auto tf_sub = sink->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", rclcpp::QoS(10),
      [&tf](tf2_msgs::msg::TFMessage::SharedPtr message) {
        for (const auto &transform : message->transforms) {
          if (transform.header.frame_id == "odom" &&
              transform.child_frame_id == "gimbal_link") {
            tf = std::move(message);
          }
        }
      });
  auto marker_sub = sink->create_subscription<visualization_msgs::msg::Marker>(
      "/aiming_point", rclcpp::QoS(10),
      [&marker](visualization_msgs::msg::Marker::SharedPtr message) {
        marker = std::move(message);
      });
  ASSERT_NE(vision_sub, nullptr);
  ASSERT_NE(gimbal_sub, nullptr);
  ASSERT_NE(hp_sub, nullptr);
  ASSERT_NE(game_sub, nullptr);
  ASSERT_NE(robot_sub, nullptr);
  ASSERT_NE(tf_sub, nullptr);
  ASSERT_NE(marker_sub, nullptr);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);
  executor.add_node(sink);
  EXPECT_EQ(read_exact(pty.master, 27U, 200ms).size(), 27U);

  // When: every frozen uplink frame is injected through the PTY master.
  const auto inject = [&pty](const std::vector<std::uint8_t> &frame) {
    ASSERT_GT(::write(pty.master, frame.data(), frame.size()), 0);
  };
  inject(fixture_slice(0U, 28U));
  spin_for(executor, 150ms);
  inject(fixture_slice(28U, 24U));
  spin_for(executor, 150ms);
  inject(fixture_slice(52U, 35U));
  inject(fixture_slice(87U, 6U));
  inject(fixture_slice(93U, 10U));
  spin_for(executor, 300ms);

  // Then: every topic carries the exact frozen field values.
  ASSERT_NE(vision, nullptr);
  EXPECT_EQ(vision->detect_color, 1U);
  EXPECT_TRUE(vision->reset_tracker);
  EXPECT_TRUE(vision->rune_enable);
  EXPECT_DOUBLE_EQ(vision->roll, 1.25);
  EXPECT_DOUBLE_EQ(vision->pitch, -2.5);
  EXPECT_DOUBLE_EQ(vision->yaw, 3.75);
  EXPECT_DOUBLE_EQ(vision->aim_x, 4.5);
  EXPECT_DOUBLE_EQ(vision->aim_y, -5.5);
  EXPECT_DOUBLE_EQ(vision->aim_z, 6.5);
  ASSERT_NE(gimbal, nullptr);
  EXPECT_TRUE(gimbal->small_yaw_ready);
  EXPECT_DOUBLE_EQ(gimbal->roll, 1.5);
  EXPECT_DOUBLE_EQ(gimbal->pitch, -2.25);
  EXPECT_DOUBLE_EQ(gimbal->small_yaw_abs, 3.5);
  EXPECT_DOUBLE_EQ(gimbal->big_yaw_abs, -4.75);
  EXPECT_DOUBLE_EQ(gimbal->small_yaw_rel, 5.125);
  ASSERT_NE(hp, nullptr);
  EXPECT_EQ(hp->red_1_robot_hp, 101U);
  EXPECT_EQ(hp->red_2_robot_hp, 102U);
  EXPECT_EQ(hp->red_3_robot_hp, 103U);
  EXPECT_EQ(hp->red_4_robot_hp, 104U);
  EXPECT_EQ(hp->red_5_robot_hp, 105U);
  EXPECT_EQ(hp->red_7_robot_hp, 106U);
  EXPECT_EQ(hp->red_outpost_hp, 107U);
  EXPECT_EQ(hp->red_base_hp, 108U);
  EXPECT_EQ(hp->blue_1_robot_hp, 109U);
  EXPECT_EQ(hp->blue_2_robot_hp, 110U);
  EXPECT_EQ(hp->blue_3_robot_hp, 111U);
  EXPECT_EQ(hp->blue_4_robot_hp, 112U);
  EXPECT_EQ(hp->blue_5_robot_hp, 113U);
  EXPECT_EQ(hp->blue_7_robot_hp, 114U);
  EXPECT_EQ(hp->blue_outpost_hp, 115U);
  EXPECT_EQ(hp->blue_base_hp, 116U);
  ASSERT_NE(game, nullptr);
  EXPECT_EQ(game->game_progress, 4U);
  EXPECT_EQ(game->stage_remain_time, 321U);
  ASSERT_NE(robot, nullptr);
  EXPECT_EQ(robot->robot_id, 7U);
  EXPECT_EQ(robot->current_hp, 456U);
  EXPECT_EQ(robot->shooter_heat, 89U);
  EXPECT_TRUE(robot->team_color);
  EXPECT_FALSE(robot->is_attacked);
  ASSERT_NE(tf, nullptr);
  tf2::Quaternion expected;
  expected.setRPY(1.25, -2.5, 3.75);
  const auto &rotation = tf->transforms.front().transform.rotation;
  EXPECT_NEAR(rotation.x, expected.x(), 1e-6);
  EXPECT_NEAR(rotation.y, expected.y(), 1e-6);
  EXPECT_NEAR(rotation.z, expected.z(), 1e-6);
  EXPECT_NEAR(rotation.w, expected.w(), 1e-6);
  ASSERT_NE(marker, nullptr);
  EXPECT_EQ(marker->header.frame_id, "odom");
  EXPECT_EQ(marker->ns, "aiming_point");
  EXPECT_DOUBLE_EQ(marker->pose.position.x, 4.5);
  EXPECT_DOUBLE_EQ(marker->pose.position.y, -5.5);
  EXPECT_DOUBLE_EQ(marker->pose.position.z, 6.5);
  EXPECT_EQ(bridge->bridge_snapshot().state,
            sentry_hardware_bridge::BridgeState::active);
  EXPECT_EQ(bridge->bridge_snapshot().parser.rx_frames, 5U);
}

} // namespace

namespace {

std::vector<std::uint8_t> wheel_odom_frame(const std::uint8_t status_flags) {
  auto frame = fixture_slice(103U, 19U);  // golden 0x5F frame
  frame[1] = status_flags;
  const auto crc =
      sentry_hardware_bridge::crc16({frame.data(), frame.size() - 2U});
  frame[17] = static_cast<std::uint8_t>(crc & 0xFFU);
  frame[18] = static_cast<std::uint8_t>((crc >> 8U) & 0xFFU);
  return frame;
}

}  // namespace

TEST_F(HardwareBridgeInterfacesPty, WheelOdomSwitchOffDecodesAndDropsFrame) {
  // Given: the default bridge (publish_wheel_odom = false).
  PtyPair pty;
  ASSERT_GE(pty.master, 0);
  auto bridge = std::make_shared<sentry_hardware_bridge::HardwareBridgeNode>(
      options(pty, 1.0));
  auto sink = std::make_shared<rclcpp::Node>("test_wheel_odom_off_sink");
  std::size_t received = 0U;
  auto sub =
      sink->create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
          "/chassis/wheel_odom", rclcpp::QoS(10).reliable(),
          [&received](
              const geometry_msgs::msg::TwistWithCovarianceStamped &) {
            ++received;
          });
  ASSERT_NE(sub, nullptr);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);
  executor.add_node(sink);
  EXPECT_EQ(read_exact(pty.master, 27U, 200ms).size(), 27U);

  // When: a valid 0x5F frame arrives.
  const auto frame = wheel_odom_frame(0x88U);
  ASSERT_EQ(::write(pty.master, frame.data(), frame.size()), 19);
  spin_for(executor, 200ms);

  // Then: nothing is published, but the frame is parsed without error.
  EXPECT_EQ(received, 0U);
  EXPECT_EQ(bridge->bridge_snapshot().parser.rx_frames, 1U);
  EXPECT_EQ(bridge->bridge_snapshot().state,
            sentry_hardware_bridge::BridgeState::active);
}

TEST_F(HardwareBridgeInterfacesPty, WheelOdomSwitchOnPublishesWithStatusCovariance) {
  // Given: publish_wheel_odom = true.
  PtyPair pty;
  ASSERT_GE(pty.master, 0);
  auto node_options = options(pty, 1.0);
  node_options.append_parameter_override("publish_wheel_odom", true);
  auto bridge = std::make_shared<sentry_hardware_bridge::HardwareBridgeNode>(
      node_options);
  auto sink = std::make_shared<rclcpp::Node>("test_wheel_odom_on_sink");
  std::vector<geometry_msgs::msg::TwistWithCovarianceStamped> msgs;
  auto sub =
      sink->create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
          "/chassis/wheel_odom", rclcpp::QoS(10).reliable(),
          [&msgs](
              const geometry_msgs::msg::TwistWithCovarianceStamped &message) {
            msgs.push_back(message);
          });
  ASSERT_NE(sub, nullptr);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);
  executor.add_node(sink);
  EXPECT_EQ(read_exact(pty.master, 27U, 200ms).size(), 27U);
  spin_for(executor, 100ms);

  // When: nominal, brake, uplink-offline and odom-invalid frames arrive.
  for (const std::uint8_t flags :
       {std::uint8_t{0x88U}, std::uint8_t{0x8AU}, std::uint8_t{0x08U},
        std::uint8_t{0x80U}}) {
    const auto frame = wheel_odom_frame(flags);
    ASSERT_EQ(::write(pty.master, frame.data(), frame.size()), 19);
    spin_for(executor, 30ms);
  }
  spin_for(executor, 100ms);

  // Then: covariance follows the status flags and angular_z is never fused.
  ASSERT_EQ(msgs.size(), 4U);
  EXPECT_EQ(msgs[0].header.frame_id, "base_link");
  EXPECT_DOUBLE_EQ(msgs[0].twist.twist.linear.x, 1.25);
  EXPECT_DOUBLE_EQ(msgs[0].twist.twist.linear.y, -0.5);
  EXPECT_DOUBLE_EQ(msgs[0].twist.twist.angular.z, 0.0);
  EXPECT_DOUBLE_EQ(msgs[0].twist.covariance[0], 0.0025);
  EXPECT_DOUBLE_EQ(msgs[0].twist.covariance[35], 1e6);
  EXPECT_DOUBLE_EQ(msgs[1].twist.covariance[0], 0.04);
  EXPECT_DOUBLE_EQ(msgs[2].twist.covariance[0], 1e6);
  EXPECT_DOUBLE_EQ(msgs[3].twist.covariance[0], 1e6);
}
