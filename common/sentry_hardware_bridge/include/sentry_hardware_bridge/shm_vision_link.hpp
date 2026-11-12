// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef SENTRY_HARDWARE_BRIDGE__SHM_VISION_LINK_HPP_
#define SENTRY_HARDWARE_BRIDGE__SHM_VISION_LINK_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "sentry_hardware_bridge/bridge_core.hpp"
#include "sentry_hardware_bridge/packets.hpp"
#include "sentry_hardware_bridge/shm_region.hpp"

namespace sentry_hardware_bridge {

struct ShmLinkConfig {
  std::string b2v_name{sentry_shm::kDefaultB2vName};
  std::string v2b_name{sentry_shm::kDefaultV2bName};
  std::int64_t heartbeat_timeout_ns{sentry_shm::kHeartbeatTimeoutNs};
  std::int64_t command_timeout_ns{sentry_shm::kCommandTimeoutNs};
};

struct ShmLinkCounters {
  std::uint64_t vision_sent{0U};
  std::uint64_t rune_sent{0U};
  std::uint64_t clear_sent{0U};     // "tracking=0, allow_fire=0" fallbacks
  std::uint64_t stale_cmds{0U};     // new cmd_id but stamp older than limit
  std::uint64_t invalid_cmds{0U};   // non-finite / unknown kind: dropped
  std::uint64_t read_failures{0U};  // seqlock could not give a consistent copy
  std::uint64_t attitude_samples{0U};
};

// ROS-free glue between the shm regions and BridgeCore. The bridge owns both
// regions. Vision commands never touch the chassis (0xA4) watchdog: only
// handle_vision_target / handle_rune_command are called, which do not refresh
// BridgeCore's last_command_.
class ShmVisionLink {
public:
  // Returns nullptr (and fills error) if a region cannot be created.
  static std::unique_ptr<ShmVisionLink> create(const ShmLinkConfig &config,
                                               std::string &error);

  // Packet observer body: 0x5A/0x5E -> attitude sample; 0x5B/0x5C/0x5D ->
  // referee snapshot. Timestamps are taken here.
  void on_packet(const Packet &packet);

  // Call once per timer tick after BridgeCore::tick. Refreshes the b2v
  // heartbeat (only while bridge_active), then consumes v2b.
  void poll(BridgeCore &core, BridgeCore::TimePoint now, bool bridge_active);

  // New selected target from a live vision process, at most once per update_id.
  std::optional<sentry_shm::SelectedTargetShm> take_selected_target();

  bool vision_alive() const noexcept { return vision_alive_; }
  const ShmLinkCounters &counters() const noexcept { return counters_; }

private:
  ShmVisionLink() = default;
  void send_clear(BridgeCore &core, BridgeCore::TimePoint now);

  ShmLinkConfig config_;
  std::unique_ptr<sentry_shm::ShmWriter<sentry_shm::B2vRegion>> b2v_;
  std::unique_ptr<sentry_shm::ShmWriter<sentry_shm::V2bRegion>> v2b_;

  // b2v accumulation (latest value of each packet type).
  sentry_shm::AttitudeSample attitude_{};
  sentry_shm::RefereeSnapshot referee_{};

  // v2b consumption state.
  std::optional<std::uint64_t> last_epoch_;
  std::optional<std::uint64_t> last_cmd_id_;
  std::uint64_t last_selected_id_{0U};
  bool vision_alive_{false};
  bool clear_pending_{false}; // last 0xA5 sent was tracking or allow_fire
  ShmLinkCounters counters_;
};

} // namespace sentry_hardware_bridge

#endif
