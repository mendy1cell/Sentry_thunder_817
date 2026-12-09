// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <poll.h>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <gtest/gtest.h>
#include <pty.h>
#include <rclcpp/rclcpp.hpp>

#include "sentry_hardware_bridge/encoder.hpp"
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

std::vector<std::uint8_t> read_frame(const int descriptor,
                                     const std::chrono::milliseconds timeout) {
  pollfd event{descriptor, POLLIN, 0};
  if (::poll(&event, 1, static_cast<int>(timeout.count())) <= 0) {
    return {};
  }
  std::array<std::uint8_t, 64> bytes{};
  const auto count = ::read(descriptor, bytes.data(), bytes.size());
  if (count <= 0) {
    return {};
  }
  return {bytes.begin(), bytes.begin() + count};
}

std::vector<std::uint8_t> zero_frame() {
  return std::get<sentry_hardware_bridge::EncodedFrame>(
             sentry_hardware_bridge::encode_watchdog_zero(
                 sentry_hardware_bridge::kSupportedSchemaVersion))
      .bytes;
}

std::vector<std::uint8_t> encoded_command_frame() {
  const sentry_hardware_bridge::ChassisTwist command{{0.25F}, {0.1F}, {0.0F},
                                                     {0.0F},  {0.0F}, {0.2F}};
  const sentry_hardware_bridge::CommandLimits limits{
      {-0.4F, 0.4F}, {-0.4F, 0.4F}, {-0.4F, 0.4F},
      {-0.8F, 0.8F}, {-0.8F, 0.8F}, {-0.8F, 0.8F}};
  return std::get<sentry_hardware_bridge::EncodedFrame>(
             sentry_hardware_bridge::encode(
                 command, limits,
                 sentry_hardware_bridge::kSupportedSchemaVersion))
      .bytes;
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

class HardwareBridgePty : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(HardwareBridgePty, WatchdogZerosThenResumesAndInvalidCommandStillLatches) {
  // Given: a ROS bridge on a real PTY and one reliable command publisher.
  PtyPair pty;
  ASSERT_GE(pty.master, 0);
  auto bridge = std::make_shared<sentry_hardware_bridge::HardwareBridgeNode>(
      options(pty, 0.1));
  auto source = std::make_shared<rclcpp::Node>("test_command_source");
  auto publisher = source->create_publisher<geometry_msgs::msg::Twist>(
      "/control/chassis_cmd_vel", rclcpp::QoS(10).reliable());
  diagnostic_msgs::msg::DiagnosticArray::SharedPtr diagnostics;
  auto diagnostic_subscription =
      source->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
          "/diagnostics", rclcpp::QoS(10).reliable(),
          [&diagnostics](
              diagnostic_msgs::msg::DiagnosticArray::SharedPtr message) {
            diagnostics = std::move(message);
          });
  ASSERT_NE(diagnostic_subscription, nullptr);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);
  executor.add_node(source);

  // When: startup, a valid Twist, timeout, and a later Twist are observed.
  EXPECT_EQ(read_frame(pty.master, 100ms), zero_frame());
  geometry_msgs::msg::Twist command;
  command.linear.x = 0.25;
  command.linear.y = 0.1;
  command.angular.z = 0.2;
  publisher->publish(command);
  spin_for(executor, 30ms);
  const auto command_frame = read_frame(pty.master, 100ms);
  spin_for(executor, 120ms);
  const auto stale_frame = read_frame(pty.master, 100ms);
  const auto idle_state = bridge->bridge_snapshot();
  EXPECT_EQ(idle_state.state, sentry_hardware_bridge::BridgeState::active);
  EXPECT_TRUE(idle_state.watchdog_expired);

  // The stream comes back: the same link carries the next command.
  publisher->publish(command);
  spin_for(executor, 30ms);
  const auto resumed_frame = read_frame(pty.master, 100ms);
  EXPECT_FALSE(bridge->bridge_snapshot().watchdog_expired);

  // An out-of-limit command is still a latched, fail-closed fault.
  command.linear.x = std::numeric_limits<double>::max();
  publisher->publish(command);
  spin_for(executor, 30ms);
  const auto fault_frame = read_frame(pty.master, 100ms);

  // Then: ownership and bytes match the runtime contract.
  EXPECT_EQ(publisher->get_subscription_count(), 1U);
  EXPECT_EQ(bridge->count_publishers("/control/chassis_cmd_vel"), 1U);
  EXPECT_EQ(command_frame, encoded_command_frame());
  EXPECT_EQ(stale_frame, zero_frame());
  EXPECT_EQ(resumed_frame, encoded_command_frame());
  EXPECT_EQ(fault_frame, zero_frame());
  EXPECT_TRUE(read_frame(pty.master, 30ms).empty());
  ASSERT_NE(diagnostics, nullptr);
  const auto &values = diagnostics->status.front().values;
  const auto referee =
      std::find_if(values.begin(), values.end(), [](const auto &entry) {
        return entry.key == "referee_publication";
      });
  ASSERT_NE(referee, values.end());
  EXPECT_EQ(referee->value, "rm_decision_interfaces");
  EXPECT_EQ(bridge->bridge_snapshot().state,
            sentry_hardware_bridge::BridgeState::stopped);
  EXPECT_EQ(bridge->bridge_snapshot().stop_reason,
            sentry_hardware_bridge::StopReason::rejected_command);
}

TEST_F(HardwareBridgePty, TwistSpinCrossesPtyAndWatchdogStopsBothFrames) {
  PtyPair pty;
  ASSERT_GE(pty.master, 0);
  auto node_options = options(pty, 0.1);
  node_options.append_parameter_override("twist_spin_control", true);
  node_options.append_parameter_override("shm_enable", false);
  auto bridge = std::make_shared<sentry_hardware_bridge::HardwareBridgeNode>(node_options);
  auto source = std::make_shared<rclcpp::Node>("split_twist_pty_source");
  auto publisher = source->create_publisher<geometry_msgs::msg::Twist>(
      "/control/chassis_cmd_vel", rclcpp::QoS(10).reliable());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);
  executor.add_node(source);
  const auto spin_frame = [](float speed) {
    return std::get<sentry_hardware_bridge::EncodedFrame>(
        sentry_hardware_bridge::encode(
            sentry_hardware_bridge::RobotControl{
                sentry_hardware_bridge::kGimbalModeAutoPatrol,
                {speed},
                sentry_hardware_bridge::kChassisSpinModeConstant,
                {0.0F},
                {0.0F}},
            sentry_hardware_bridge::kSupportedSchemaVersion)).bytes;
  };
  auto expected_start = spin_frame(0.0F);
  const auto zero = zero_frame();
  expected_start.insert(expected_start.end(), zero.begin(), zero.end());
  EXPECT_EQ(read_frame(pty.master, 100ms), expected_start);
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = 0.25; cmd.linear.y = 0.1; cmd.angular.z = 0.2;
  publisher->publish(cmd);
  spin_for(executor, 30ms);
  auto expected_command = encoded_command_frame();
  const auto spin = spin_frame(0.2F);
  expected_command.insert(expected_command.end(), spin.begin(), spin.end());
  EXPECT_EQ(read_frame(pty.master, 100ms), expected_command);
  spin_for(executor, 120ms);
  EXPECT_EQ(read_frame(pty.master, 100ms), expected_start);
  EXPECT_TRUE(bridge->bridge_snapshot().watchdog_expired);
}

TEST_F(HardwareBridgePty, ChassisCalibrationRotatesAndScalesTheCommandOnTheWire) {
  // Given: a bridge configured for the sentry27 firmware (gain 5x, axes rotated -90 deg) and a profile
  // cap of 0.4 m/s. A ROS "forward 0.2 m/s" must reach the MCU as vx=0, vy=-1.0 (= forward after the
  // firmware's 0.2 auto-mode scale), and the cap must still bind the uncompensated command.
  PtyPair pty;
  ASSERT_GE(pty.master, 0);
  auto node_options = options(pty, 1.0);
  node_options.append_parameter_override("chassis_linear_gain", 5.0);
  node_options.append_parameter_override("chassis_axis_rotation_deg", -90.0);
  auto bridge = std::make_shared<sentry_hardware_bridge::HardwareBridgeNode>(node_options);
  auto source = std::make_shared<rclcpp::Node>("test_calibration_source");
  auto publisher = source->create_publisher<geometry_msgs::msg::Twist>(
      "/control/chassis_cmd_vel", rclcpp::QoS(10).reliable());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);
  executor.add_node(source);
  EXPECT_EQ(read_frame(pty.master, 100ms), zero_frame());

  // When: forward 0.2 m/s is published.
  geometry_msgs::msg::Twist command;
  command.linear.x = 0.2;
  command.angular.z = 0.2;
  publisher->publish(command);
  spin_for(executor, 30ms);
  const auto frame = read_frame(pty.master, 100ms);

  // Then: the wire frame equals the encoding of (vx=0, vy=-1.0).
  const sentry_hardware_bridge::ChassisTwist expected{{0.0F}, {-1.0F}, {0.0F},
                                                      {0.0F}, {0.0F},  {0.2F}};
  const sentry_hardware_bridge::ComponentLimit wide{-2.0F, 2.0F};
  const sentry_hardware_bridge::CommandLimits limits{
      wide, wide, wide, {-0.8F, 0.8F}, {-0.8F, 0.8F}, {-0.8F, 0.8F}};
  EXPECT_EQ(frame, std::get<sentry_hardware_bridge::EncodedFrame>(
                       sentry_hardware_bridge::encode(
                           expected, limits,
                           sentry_hardware_bridge::kSupportedSchemaVersion))
                       .bytes);
  EXPECT_EQ(bridge->bridge_snapshot().state, sentry_hardware_bridge::BridgeState::active);

  // And: an intent above the 0.4 m/s cap is still rejected as before (permanent stop).
  command.linear.x = 0.45;
  publisher->publish(command);
  spin_for(executor, 30ms);
  EXPECT_EQ(bridge->bridge_snapshot().state, sentry_hardware_bridge::BridgeState::stopped);
  EXPECT_EQ(bridge->bridge_snapshot().stop_reason,
            sentry_hardware_bridge::StopReason::rejected_command);
}

TEST_F(HardwareBridgePty, ParsesFragmentedRxAndStopsOnUnplugWithoutReopen) {
  // Given: a bridge and a valid RX fixture mixed with unknown and bad bytes.
  PtyPair pty;
  ASSERT_GE(pty.master, 0);
  auto bridge = std::make_shared<sentry_hardware_bridge::HardwareBridgeNode>(
      options(pty, 1.0));
  EXPECT_EQ(read_frame(pty.master, 100ms), zero_frame());
  std::ifstream input(SENTRY_TEST_FIXTURE_PATH, std::ios::binary);
  const std::vector<std::uint8_t> fixture{std::istreambuf_iterator<char>(input),
                                          std::istreambuf_iterator<char>()};
  std::vector<std::uint8_t> rx(fixture.begin(), fixture.begin() + 28);
  auto bad = rx;
  bad.back() ^= 0x01U;
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);

  // When: fragmented RX, corruption, truncation, and unplug reach the node.
  const std::array<std::uint8_t, 3> first{0x01U, rx[0], rx[1]};
  ASSERT_EQ(::write(pty.master, first.data(), first.size()), 3);
  spin_for(executor, 20ms);
  ASSERT_GT(::write(pty.master, rx.data() + 2, rx.size() - 2), 0);
  ASSERT_GT(::write(pty.master, bad.data(), bad.size()), 0);
  ASSERT_EQ(::write(pty.master, rx.data(), 2), 2);
  spin_for(executor, 30ms);
  ::close(pty.master);
  pty.master = -1;
  spin_for(executor, 30ms);

  // Then: valid data maps once, corruption maps nothing, and unplug is final.
  const auto snapshot = bridge->bridge_snapshot();
  EXPECT_EQ(snapshot.parser.rx_frames, 1U);
  EXPECT_EQ(snapshot.parser.malformed_frames, 1U);
  EXPECT_GE(snapshot.parser.unknown_bytes, 1U);
  EXPECT_EQ(snapshot.parser.truncated_frames, 1U);
  EXPECT_EQ(snapshot.state, sentry_hardware_bridge::BridgeState::stopped);
  EXPECT_EQ(snapshot.stop_reason,
            sentry_hardware_bridge::StopReason::read_fault);
}

TEST_F(HardwareBridgePty, StoppedDiagnosticsAreRateLimitedAfterLatchStop) {
  // Given: a bridge on a real PTY and a subscriber counting /diagnostics.
  PtyPair pty;
  ASSERT_GE(pty.master, 0);
  auto bridge = std::make_shared<sentry_hardware_bridge::HardwareBridgeNode>(
      options(pty, 0.1));
  auto source = std::make_shared<rclcpp::Node>("test_diagnostics_counter");
  auto publisher = source->create_publisher<geometry_msgs::msg::Twist>(
      "/control/chassis_cmd_vel", rclcpp::QoS(10).reliable());
  std::atomic<int> diagnostics_count{0};
  auto diagnostic_subscription =
      source->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
          "/diagnostics", rclcpp::QoS(10).reliable(),
          [&diagnostics_count](const diagnostic_msgs::msg::DiagnosticArray &) {
            diagnostics_count.fetch_add(1);
          });
  ASSERT_NE(diagnostic_subscription, nullptr);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);
  executor.add_node(source);
  EXPECT_EQ(read_frame(pty.master, 100ms), zero_frame());

  // When: a malformed command latches the permanent stop, then the measured
  // window spans 2.5 s of the stopped state.
  geometry_msgs::msg::Twist command;
  command.linear.x = std::numeric_limits<double>::max();
  publisher->publish(command);
  const auto stop_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (bridge->bridge_snapshot().state !=
         sentry_hardware_bridge::BridgeState::stopped) {
    executor.spin_some();
    ASSERT_LT(std::chrono::steady_clock::now(), stop_deadline)
        << "bridge never latched the permanent stop";
    std::this_thread::sleep_for(1ms);
  }
  const auto window = std::chrono::milliseconds(2500);
  const auto window_deadline = std::chrono::steady_clock::now() + window;
  const int before = diagnostics_count.load();
  while (std::chrono::steady_clock::now() < window_deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(1ms);
  }
  const int counted = diagnostics_count.load() - before;

  // Then: the stopped node still reports on /diagnostics, but at a bounded
  // rate (<= 2 Hz over the measured window), not once per 5 ms tick.
  EXPECT_GE(counted, 1);
  const double rate_hz =
      static_cast<double>(counted) /
      (std::chrono::duration_cast<std::chrono::duration<double>>(window)
           .count());
  EXPECT_LE(rate_hz, 2.0) << "counted " << counted
                          << " diagnostics messages in 2.5 s";
}

} // namespace
