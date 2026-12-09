// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
// Modified 2026 Thunder Team

#include "sentry_hardware_bridge/bridge_core.hpp"

#include <string_view>
#include <utility>
#include <variant>

#include "sentry_hardware_bridge/encoder.hpp"

namespace sentry_hardware_bridge {
namespace {

constexpr std::chrono::milliseconds kWriteTimeout{20};

std::optional<std::vector<std::uint8_t>>
zero_frame(const std::string_view schema_version) {
  const auto encoded = encode_watchdog_zero(schema_version);
  if (std::holds_alternative<ProtocolError>(encoded)) {
    return std::nullopt;
  }
  return std::get<EncodedFrame>(encoded).bytes;
}

} // namespace

BridgeCore::BridgeCore(RuntimeConfig config,
                       std::unique_ptr<FrameTransport> transport,
                       const bool twist_spin_control)
    : twist_spin_control_(twist_spin_control), config_(std::move(config)), transport_(std::move(transport)),
      parser_(config_.schema_version) {}

bool BridgeCore::start(const TimePoint now) {
  if (state_ != BridgeState::starting || !transport_ ||
      !transport_->is_open()) {
    return false;
  }
  const auto frame = zero_frame(config_.schema_version);
  ++counters_.startup_zero_attempts;
  if (!frame || !send_motion_zero()) {
    ++counters_.transport_faults;
    safe_stop(StopReason::startup_write, false);
    return false;
  }
  last_command_ = now;
  state_ = BridgeState::active;
  return true;
}

bool BridgeCore::handle_command(const ChassisTwist &command,
                                 const TimePoint now) {
  if (state_ != BridgeState::active) {
    return false;
  }
  const auto encoded = encode(command, config_.command_limits, config_.schema_version);
  if (std::holds_alternative<ProtocolError>(encoded)) {
    return dispatch_encoded(encoded);
  }
  // A4 must arrive first: the MCU accepts A3 only after a fresh A4.
  // For a stop, clear A3 first to avoid retaining rotation after an A4 zero.
  const RobotControl spin{gimbal_mode_, command.angular_z,
                          kChassisSpinModeConstant, {gaze_yaw_world_},
                          {sector_half_span_}};
  if (twist_spin_control_ && command.angular_z.value == 0.0F &&
      !dispatch_encoded(encode(spin, config_.schema_version))) return false;
  if (!dispatch_encoded(encoded)) return false;
  if (twist_spin_control_ && command.angular_z.value != 0.0F &&
      !dispatch_encoded(encode(spin, config_.schema_version))) return false;
  last_command_ = now;
  watchdog_expired_ = false;
  return true;
}

bool BridgeCore::handle_vision_target(const VisionTarget &command,
                                      const TimePoint now) {
  (void)now;
  if (state_ != BridgeState::active) {
    return false;
  }
  return dispatch_encoded(
      encode(command, config_.schema_version));
}

bool BridgeCore::handle_rune_command(const RuneCommand &command,
                                     const TimePoint now) {
  (void)now;
  if (state_ != BridgeState::active) {
    return false;
  }
  return dispatch_encoded(
      encode(command, config_.schema_version));
}

bool BridgeCore::handle_robot_control(const RobotControl &command,
                                      const TimePoint now) {
  (void)now;
  if (state_ != BridgeState::active) {
    return false;
  }
  if (twist_spin_control_) {
    // The Twist path owns A3 rotation. Cache only the independent gimbal
    // arbitration fields. Reject nonzero external spin rather than letting two
    // writers race.
    if (command.chassis_spin_velocity.value != 0.0F ||
        command.chassis_spin_mode > kChassisSpinModeConstant) {
      ++counters_.rejected_commands;
      safe_stop(StopReason::rejected_command, true);
      return false;
    }
    const RobotControl probe{command.gimbal_mode, {0.0F},
                             kChassisSpinModeConstant, command.gaze_yaw_world,
                             command.sector_half_span};
    if (std::holds_alternative<ProtocolError>(
            encode(probe, config_.schema_version))) {
      ++counters_.rejected_commands;
      safe_stop(StopReason::rejected_command, true);
      return false;
    }
    gimbal_mode_ = command.gimbal_mode;
    gaze_yaw_world_ = command.gaze_yaw_world.value;
    sector_half_span_ = command.sector_half_span.value;
    return true;
  }
  return dispatch_encoded(encode(command, config_.schema_version));
}

bool BridgeCore::dispatch_encoded(const EncodeResult &encoded) {
  if (std::holds_alternative<ProtocolError>(encoded)) {
    ++counters_.rejected_commands;
    safe_stop(StopReason::rejected_command, true);
    return false;
  }
  const auto &frame = std::get<EncodedFrame>(encoded).bytes;
  if (transport_->write_frame(frame, kWriteTimeout)) {
    ++counters_.transport_faults;
    safe_stop(StopReason::command_write, true);
    return false;
  }
  ++counters_.command_frames;
  return true;
}

void BridgeCore::tick(const TimePoint now) {
  if (state_ != BridgeState::active) {
    return;
  }
  auto read = transport_->read_available();
  if (std::holds_alternative<TransportError>(read)) {
    ++counters_.transport_faults;
    parser_.finish_truncated();
    safe_stop(StopReason::read_fault, true);
    return;
  }
  handle_packets(parser_.push(std::get<std::vector<std::uint8_t>>(read)));
  if (!watchdog_expired_ && now - last_command_ >= config_.watchdog_timeout) {
    expire_watchdog();
  }
}

// A silent command source must stop the robot, but it must not take the whole
// link down: send one zero twist and keep the port open so the next command
// resumes motion. Faults (write/read errors, rejected commands) still latch.
void BridgeCore::expire_watchdog() {
  ++counters_.watchdog_trips;
  ++counters_.safety_zero_attempts;
  if (!send_motion_zero()) {
    ++counters_.transport_faults;
    safe_stop(StopReason::command_write, false);
    return;
  }
  watchdog_expired_ = true;
}

void BridgeCore::shutdown() {
  if (state_ == BridgeState::active) {
    safe_stop(StopReason::shutdown, true);
  } else if (transport_) {
    transport_->close();
  }
}

void BridgeCore::set_packet_observer(PacketObserver observer) {
  packet_observer_ = std::move(observer);
}

BridgeSnapshot BridgeCore::snapshot() const {
  return {state_,       stop_reason_,  counters_, parser_.counters(),
          game_status_, robot_status_, team_hp_,  watchdog_expired_};
}

void BridgeCore::safe_stop(const StopReason reason, const bool attempt_zero) {
  if (state_ == BridgeState::stopped) {
    return;
  }
  if (attempt_zero && transport_ && transport_->is_open()) {
    ++counters_.safety_zero_attempts;
    (void)send_motion_zero();
  }
  if (transport_) {
    transport_->close();
  }
  stop_reason_ = reason;
  state_ = BridgeState::stopped;
}

bool BridgeCore::send_motion_zero() {
  bool ok = true;
  if (twist_spin_control_) {
    const auto encoded = encode(
        RobotControl{gimbal_mode_, {0.0F}, kChassisSpinModeConstant,
                     {gaze_yaw_world_}, {sector_half_span_}},
        config_.schema_version);
    if (std::holds_alternative<ProtocolError>(encoded) ||
        transport_->write_frame(std::get<EncodedFrame>(encoded).bytes, kWriteTimeout)) {
      ok = false;
    }
  }
  const auto frame = zero_frame(config_.schema_version);
  if (!frame || transport_->write_frame(*frame, kWriteTimeout)) ok = false;
  return ok;
}

void BridgeCore::handle_packets(const std::vector<Packet> &packets) {
  for (const auto &packet : packets) {
    if (packet_observer_) {
      packet_observer_(packet);
    }
    if (const auto *game = std::get_if<GameStatus>(&packet)) {
      game_status_.emplace(map_game_status(*game));
      continue;
    }
    if (const auto *robot = std::get_if<RobotStatus>(&packet)) {
      robot_status_.emplace(map_robot_status(*robot));
      const auto next = observe_robot_status(MappingState{team_color_}, *robot);
      team_color_ = next.team_color;
      continue;
    }
    if (const auto *hp = std::get_if<AllRobotHp>(&packet)) {
      const auto mapped = map_team_hp(MappingState{team_color_}, *hp);
      if (std::holds_alternative<TeamHpPatch>(mapped)) {
        team_hp_.emplace(std::get<TeamHpPatch>(mapped));
      } else {
        ++counters_.hp_unavailable;
      }
    }
  }
}

} // namespace sentry_hardware_bridge
