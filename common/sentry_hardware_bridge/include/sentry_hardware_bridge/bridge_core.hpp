// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
// Modified 2026 Thunder Team

#ifndef SENTRY_HARDWARE_BRIDGE__BRIDGE_CORE_HPP_
#define SENTRY_HARDWARE_BRIDGE__BRIDGE_CORE_HPP_

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>

#include "sentry_hardware_bridge/encoder.hpp"
#include "sentry_hardware_bridge/mapping.hpp"
#include "sentry_hardware_bridge/runtime_config.hpp"
#include "sentry_hardware_bridge/stream_parser.hpp"
#include "sentry_hardware_bridge/transport.hpp"

namespace sentry_hardware_bridge {

enum class BridgeState : std::uint8_t { starting, active, stopped };
enum class StopReason : std::uint8_t {
  none,
  startup_write,
  rejected_command,
  command_write,
  watchdog,
  read_fault,
  shutdown
};

struct BridgeCounters {
  std::uint64_t startup_zero_attempts{0U};
  std::uint64_t safety_zero_attempts{0U};
  std::uint64_t command_frames{0U};
  std::uint64_t rejected_commands{0U};
  std::uint64_t watchdog_trips{0U};
  std::uint64_t transport_faults{0U};
  std::uint64_t hp_unavailable{0U};
};

struct BridgeSnapshot {
  const BridgeState state;
  const StopReason stop_reason;
  const BridgeCounters bridge;
  const ParserCounters parser;
  const std::optional<GameStatusPatch> game_status;
  const std::optional<RobotStatusPatch> robot_status;
  const std::optional<TeamHpPatch> team_hp;
  // True while the chassis watchdog has expired and a zero twist was sent.
  // The bridge stays active and clears this on the next valid chassis command.
  const bool watchdog_expired;
};

class BridgeCore {
public:
  using TimePoint = std::chrono::steady_clock::time_point;
  // Invoked once per decoded uplink packet, on the transport tick thread,
  // only while the bridge is active. Never called after a permanent stop.
  using PacketObserver = std::function<void(const Packet &)>;

  BridgeCore(RuntimeConfig config, std::unique_ptr<FrameTransport> transport,
             bool twist_spin_control = false);
  bool start(TimePoint now);
  bool handle_command(const ChassisTwist &command, TimePoint now);
  // Vision/rune/control downlink frames share the fail-closed encode/write
  // semantics of chassis commands but never refresh the chassis watchdog.
  bool handle_vision_target(const VisionTarget &command, TimePoint now);
  bool handle_rune_command(const RuneCommand &command, TimePoint now);
  bool handle_robot_control(const RobotControl &command, TimePoint now);
  void tick(TimePoint now);
  void shutdown();
  BridgeSnapshot snapshot() const;
  void set_packet_observer(PacketObserver observer);

private:
  bool dispatch_encoded(const EncodeResult &encoded);
  void safe_stop(StopReason reason, bool attempt_zero);
  void handle_packets(const std::vector<Packet> &packets);
  void expire_watchdog();
  bool send_motion_zero();

  bool twist_spin_control_{false};
  std::uint8_t gimbal_mode_{kGimbalModeAutoPatrol};
  float gaze_yaw_world_{0.0F};
  float sector_half_span_{0.0F};
  RuntimeConfig config_;
  std::unique_ptr<FrameTransport> transport_;
  StreamParser parser_;
  BridgeState state_{BridgeState::starting};
  StopReason stop_reason_{StopReason::none};
  BridgeCounters counters_;
  TimePoint last_command_{};
  bool watchdog_expired_{false};
  std::optional<TeamColor> team_color_;
  std::optional<GameStatusPatch> game_status_;
  std::optional<RobotStatusPatch> robot_status_;
  std::optional<TeamHpPatch> team_hp_;
  PacketObserver packet_observer_;
};

} // namespace sentry_hardware_bridge

#endif
