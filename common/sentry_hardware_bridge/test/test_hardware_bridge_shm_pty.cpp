// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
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

#include <gtest/gtest.h>
#include <pty.h>
#include <rclcpp/rclcpp.hpp>

#include <auto_aim_interfaces/msg/target.hpp>

#include "sentry_hardware_bridge/encoder.hpp"
#include "sentry_hardware_bridge/hardware_bridge_node.hpp"
#include "sentry_hardware_bridge/shm_protocol.hpp"
#include "sentry_hardware_bridge/shm_region.hpp"

namespace {
using namespace std::chrono_literals;
namespace shb = sentry_hardware_bridge;
using namespace sentry_shm;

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
  std::array<std::uint8_t, 128> bytes{};
  const auto count = ::read(descriptor, bytes.data(), bytes.size());
  if (count <= 0) {
    return {};
  }
  return {bytes.begin(), bytes.begin() + count};
}

std::vector<std::uint8_t> zero_frame() {
  return std::get<shb::EncodedFrame>(
             shb::encode_watchdog_zero(shb::kSupportedSchemaVersion))
      .bytes;
}

std::string unique_name(const char *tag) {
  static std::atomic<int> counter{0};
  return std::string("/sentry_test_") + tag + "_" + std::to_string(::getpid()) +
         "_" + std::to_string(counter++);
}

// Fixture-like target: tracking, allow_fire, id 3, 4 armors, floats 1..12.
shb::VisionTarget target(const bool tracking, const bool allow_fire) {
  return shb::VisionTarget{tracking, allow_fire, 3U, 4U, {1.0F}, {2.0F}, {3.0F},
                           {4.0F},   {5.0F},     {6.0F},  {7.0F}, {8.0F}, {9.0F},
                           {10.0F},  {11.0F},    {12.0F}};
}
std::vector<std::uint8_t> frame_of(const shb::VisionTarget &t) {
  return std::get<shb::EncodedFrame>(shb::encode(t, shb::kSupportedSchemaVersion))
      .bytes;
}
std::vector<std::uint8_t> clear_frame() {
  return frame_of(shb::VisionTarget{false, false, 0U, 0U, {0.0F}, {0.0F}, {0.0F},
                                    {0.0F}, {0.0F}, {0.0F}, {0.0F}, {0.0F},
                                    {0.0F}, {0.0F}, {0.0F}, {0.0F}});
}

class ShmPty : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void start(const double watchdog, const bool shm_enable = true,
             const std::string &selected_topic = "") {
    ASSERT_GE(pty.master, 0);
    b2v_name = unique_name("b2v");
    v2b_name = unique_name("v2b");
    bridge = std::make_shared<shb::HardwareBridgeNode>(
        rclcpp::NodeOptions().parameter_overrides(
            {rclcpp::Parameter("mode", "bench_loopback"),
             rclcpp::Parameter("device_path", pty.path),
             rclcpp::Parameter("watchdog_timeout", watchdog),
             rclcpp::Parameter("linear_limit", 0.4),
             rclcpp::Parameter("angular_limit", 0.8),
             rclcpp::Parameter("shm_enable", shm_enable),
             rclcpp::Parameter("shm_b2v_name", b2v_name),
             rclcpp::Parameter("shm_v2b_name", v2b_name),
             rclcpp::Parameter("shm_publish_selected_target_topic",
                               selected_topic)}));
    executor.add_node(bridge);
    ASSERT_EQ(read_frame(pty.master, 100ms), zero_frame());
  }
  void attach_vision() {
    std::string error;
    vision = ShmWriter<V2bRegion>::attach(v2b_name, kMagicV2b, error);
    ASSERT_NE(vision, nullptr) << error;
    header_begin_session(vision->get().header, static_cast<std::uint32_t>(::getpid()),
                         now_mono_ns());
  }
  void write_cmd(const std::uint8_t kind, const std::uint8_t bits,
                 const std::array<float, 12> &f, const bool new_id = true,
                 const std::uint64_t stamp = 0U) {
    V2bCommand cmd{};
    cmd.cmd_id = new_id ? ++next_id : next_id;
    cmd.stamp_mono_ns = stamp != 0U ? stamp : now_mono_ns();
    cmd.kind = kind;
    cmd.bits = bits;
    for (std::size_t i = 0; i < f.size(); ++i) {
      cmd.f[i] = f[i];
    }
    seqlock_write(vision->get().cmd, cmd);
  }
  // Spin the bridge; keep the vision heartbeat alive unless beating is off.
  void spin(const std::chrono::milliseconds duration, const bool beat = true) {
    const auto deadline = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < deadline) {
      if (beat && vision) {
        header_beat(vision->get().header);
      }
      executor.spin_some();
      std::this_thread::sleep_for(1ms);
    }
  }

  PtyPair pty;
  std::string b2v_name;
  std::string v2b_name;
  std::shared_ptr<shb::HardwareBridgeNode> bridge;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::unique_ptr<ShmWriter<V2bRegion>> vision;
  std::uint64_t next_id{0U};
};

constexpr std::array<float, 12> kFloats{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};

TEST_F(ShmPty, V2bVisionCommandBecomesExactA5Frame) {
  start(1.0);
  attach_vision();
  write_cmd(kCmdKindVision, pack_vision_bits(true, true, 3U, 4U), kFloats);
  spin(30ms);
  const auto frame = read_frame(pty.master, 100ms);
  ASSERT_EQ(frame.size(), 52U);
  EXPECT_EQ(frame[0], 0xA5U);
  EXPECT_EQ(frame, frame_of(target(true, true)));
}

TEST_F(ShmPty, SameCmdIdIsNotResent) {
  start(1.0);
  attach_vision();
  write_cmd(kCmdKindVision, pack_vision_bits(true, false, 3U, 4U), kFloats);
  spin(30ms);
  EXPECT_EQ(read_frame(pty.master, 100ms), frame_of(target(true, false)));
  write_cmd(kCmdKindVision, pack_vision_bits(true, false, 3U, 4U), kFloats, false);
  spin(40ms);
  EXPECT_TRUE(read_frame(pty.master, 20ms).empty());
  // A new id sent again while still fresh is forwarded.
  write_cmd(kCmdKindVision, pack_vision_bits(true, false, 3U, 4U), kFloats);
  spin(30ms);
  EXPECT_EQ(read_frame(pty.master, 100ms), frame_of(target(true, false)));
}

TEST_F(ShmPty, StaleCommandSendsOneNotTrackingFrameThenSilence) {
  start(1.0);
  attach_vision();
  write_cmd(kCmdKindVision, pack_vision_bits(true, true, 3U, 4U), kFloats);
  spin(30ms);
  EXPECT_EQ(read_frame(pty.master, 100ms), frame_of(target(true, true)));
  // Heartbeat stays alive, but the command is older than 100 ms.
  spin(150ms);
  EXPECT_EQ(read_frame(pty.master, 100ms), clear_frame());
  spin(200ms);
  EXPECT_TRUE(read_frame(pty.master, 20ms).empty());
}

TEST_F(ShmPty, DeadHeartbeatSendsOneNotTrackingFrameThenSilence) {
  start(1.0);
  attach_vision();
  write_cmd(kCmdKindVision, pack_vision_bits(true, true, 3U, 4U), kFloats);
  spin(30ms);
  EXPECT_EQ(read_frame(pty.master, 100ms), frame_of(target(true, true)));
  spin(120ms, /*beat=*/false); // heartbeat older than 50 ms, cmd older than 100 ms
  EXPECT_EQ(read_frame(pty.master, 100ms), clear_frame());
  spin(200ms, false);
  EXPECT_TRUE(read_frame(pty.master, 20ms).empty());
}

TEST_F(ShmPty, CommandWithoutLiveHeartbeatIsIgnored) {
  start(1.0);
  attach_vision();
  std::this_thread::sleep_for(70ms); // the attach heartbeat goes stale
  write_cmd(kCmdKindVision, pack_vision_bits(true, true, 3U, 4U), kFloats);
  spin(100ms, /*beat=*/false);
  EXPECT_TRUE(read_frame(pty.master, 20ms).empty());
}

TEST_F(ShmPty, NoVisionProcessMeansNoA5OrA6) {
  start(1.0);
  spin(300ms);
  EXPECT_TRUE(read_frame(pty.master, 30ms).empty());
  EXPECT_EQ(bridge->bridge_snapshot().bridge.command_frames, 0U);
}

TEST_F(ShmPty, ShmDisabledMeansNoRegionsAndNoA5) {
  start(1.0, /*shm_enable=*/false);
  std::string error;
  EXPECT_EQ(ShmReader<V2bRegion>::attach(v2b_name, kMagicV2b, error), nullptr);
  spin(100ms);
  EXPECT_TRUE(read_frame(pty.master, 30ms).empty());
}

TEST_F(ShmPty, RuneCommandBecomesA6AndIsNeverZeroFilled) {
  start(1.0);
  attach_vision();
  write_cmd(kCmdKindRune, kRuneBitFireAdvice, {0.5F, -0.25F, 0.1F, 0.2F, 3.0F});
  spin(30ms);
  const auto expected = std::get<shb::EncodedFrame>(
      shb::encode(shb::RuneCommand{{0.5F}, {-0.25F}, {0.1F}, {0.2F}, {3.0F}, true},
                  shb::kSupportedSchemaVersion)).bytes;
  EXPECT_EQ(read_frame(pty.master, 100ms), expected);
  spin(300ms); // goes stale: nothing is sent
  EXPECT_TRUE(read_frame(pty.master, 30ms).empty());
}

TEST_F(ShmPty, NonFiniteCommandIsDroppedWithoutLatchingTheBridge) {
  start(1.0);
  attach_vision();
  auto bad = kFloats;
  bad[3] = std::numeric_limits<float>::quiet_NaN();
  write_cmd(kCmdKindVision, pack_vision_bits(true, true, 3U, 4U), bad);
  spin(30ms);
  EXPECT_TRUE(read_frame(pty.master, 20ms).empty());
  EXPECT_EQ(bridge->bridge_snapshot().state, shb::BridgeState::active);
  write_cmd(kCmdKindVision, pack_vision_bits(true, true, 3U, 4U), kFloats);
  spin(30ms);
  EXPECT_EQ(read_frame(pty.master, 100ms), frame_of(target(true, true)));
}

TEST_F(ShmPty, VisionTrafficNeverRefreshesTheChassisWatchdog) {
  start(0.15);
  attach_vision();
  const auto deadline = std::chrono::steady_clock::now() + 500ms;
  while (std::chrono::steady_clock::now() < deadline) {
    write_cmd(kCmdKindVision, pack_vision_bits(true, true, 3U, 4U), kFloats);
    spin(10ms);
    read_frame(pty.master, 0ms);
  }
  const auto snapshot = bridge->bridge_snapshot();
  EXPECT_TRUE(snapshot.watchdog_expired);
  EXPECT_GE(snapshot.bridge.watchdog_trips, 1U);
  EXPECT_EQ(snapshot.state, shb::BridgeState::active);
}

TEST_F(ShmPty, UplinkPacketsFillAttitudeRingAndRefereeSnapshot) {
  start(1.0);
  std::string error;
  auto reader = ShmReader<B2vRegion>::attach(b2v_name, kMagicB2v, error);
  ASSERT_NE(reader, nullptr) << error;
  std::ifstream input(SENTRY_TEST_FIXTURE_PATH, std::ios::binary);
  const std::vector<std::uint8_t> fixture{std::istreambuf_iterator<char>(input),
                                          std::istreambuf_iterator<char>()};
  ASSERT_GE(fixture.size(), 103U);
  ASSERT_EQ(::write(pty.master, fixture.data(), 103), 103);
  spin(50ms, false);
  const auto &region = reader->get();
  ASSERT_EQ(ring_count(region.ring), 2U);
  AttitudeSample first{};
  AttitudeSample second{};
  ASSERT_TRUE(ring_read(region.ring, 1U, first));
  ASSERT_TRUE(ring_read(region.ring, 2U, second));
  EXPECT_EQ(first.source, 0x5AU);
  EXPECT_EQ(second.source, 0x5EU);
  EXPECT_NE(first.flags & kAttFlagHaveVision, 0U);
  EXPECT_EQ(first.flags & kAttFlagHaveGimbal, 0U);
  EXPECT_NE(second.flags & kAttFlagHaveVision, 0U);
  EXPECT_NE(second.flags & kAttFlagHaveGimbal, 0U);
  EXPECT_FLOAT_EQ(second.yaw, first.yaw);
  EXPECT_NE(first.rx_mono_ns, 0U);
  EXPECT_NE(first.rx_real_ns, 0U);
  EXPECT_LE(first.rx_mono_ns, second.rx_mono_ns);
  RefereeSnapshot referee{};
  ASSERT_TRUE(seqlock_read(region.referee, referee));
  EXPECT_EQ(referee.valid_mask, kRefValidHp | kRefValidGame | kRefValidRobot);
  EXPECT_EQ(referee.update_id, 3U);
  EXPECT_NE(referee.robot_hp[0], 0U);
  // Bridge heartbeat is alive.
  EXPECT_TRUE(header_alive(region.header, now_mono_ns(), kHeartbeatTimeoutNs));
}

TEST_F(ShmPty, SelectedTargetIsPublishedOnRosWithoutLoopingIntoA5) {
  start(1.0, true, "/tracker/target");
  attach_vision();
  auto listener = std::make_shared<rclcpp::Node>("selected_listener");
  std::vector<auto_aim_interfaces::msg::Target> received;
  auto sub = listener->create_subscription<auto_aim_interfaces::msg::Target>(
      "/tracker/target", rclcpp::SensorDataQoS(),
      [&received](const auto_aim_interfaces::msg::Target &m) {
        received.push_back(m);
      });
  executor.add_node(listener);
  spin(300ms); // discovery
  SelectedTargetShm selected{};
  selected.update_id = 1U;
  selected.stamp_mono_ns = now_mono_ns();
  selected.tracking = 1U;
  selected.id = 3U;
  selected.armors_num = 4U;
  selected.state[0] = 1.5F;
  selected.state[8] = 0.25F;
  seqlock_write(vision->get().selected, selected);
  spin(200ms);
  ASSERT_EQ(received.size(), 1U);
  EXPECT_TRUE(received[0].tracking);
  EXPECT_EQ(received[0].id, "3");
  EXPECT_EQ(received[0].armors_num, 4);
  EXPECT_FLOAT_EQ(received[0].position.x, 1.5F);
  EXPECT_FLOAT_EQ(received[0].radius_1, 0.25F);
  EXPECT_EQ(received[0].header.frame_id, "odom");
  // The bridge's own publication must not come back as a 0xA5.
  EXPECT_TRUE(read_frame(pty.master, 30ms).empty());
  EXPECT_EQ(bridge->bridge_snapshot().bridge.command_frames, 0U);
  executor.remove_node(listener);
}

TEST_F(ShmPty, RegionsAreUnlinkedWhenTheBridgeExits) {
  start(1.0);
  std::string error;
  ASSERT_NE(ShmReader<V2bRegion>::attach(v2b_name, kMagicV2b, error), nullptr);
  executor.remove_node(bridge);
  bridge.reset();
  EXPECT_EQ(ShmReader<V2bRegion>::attach(v2b_name, kMagicV2b, error), nullptr);
  EXPECT_EQ(ShmReader<B2vRegion>::attach(b2v_name, kMagicB2v, error), nullptr);
}

} // namespace
