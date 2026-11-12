// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include "sentry_hardware_bridge/shm_vision_link.hpp"

#include <cmath>

#include <unistd.h>
#include <variant>

namespace sentry_hardware_bridge {
namespace {
using namespace sentry_shm;

bool all_finite(const float *values, const std::size_t count) {
  for (std::size_t i = 0U; i < count; ++i) {
    if (!std::isfinite(values[i])) {
      return false;
    }
  }
  return true;
}
} // namespace

std::unique_ptr<ShmVisionLink> ShmVisionLink::create(const ShmLinkConfig &config,
                                                     std::string &error) {
  std::unique_ptr<ShmVisionLink> link(new ShmVisionLink());
  link->config_ = config;
  link->b2v_ = ShmWriter<B2vRegion>::create(config.b2v_name, kMagicB2v, error);
  if (!link->b2v_) {
    return nullptr;
  }
  link->v2b_ = ShmWriter<V2bRegion>::create(config.v2b_name, kMagicV2b, error);
  if (!link->v2b_) {
    return nullptr;
  }
  // The bridge is the only b2v writer: publish pid / epoch right away.
  header_begin_session(link->b2v_->get().header,
                       static_cast<std::uint32_t>(::getpid()),
                       now_mono_ns() ^ (static_cast<std::uint64_t>(::getpid()) << 40U));
  return link;
}

void ShmVisionLink::on_packet(const Packet &packet) {
  auto &region = b2v_->get();
  const std::uint64_t mono = now_mono_ns();
  const std::uint64_t real = now_real_ns();
  bool attitude_updated = false;
  const auto set_flag = [this](const std::uint32_t flag, const bool on) {
    attitude_.flags = on ? (attitude_.flags | flag) : (attitude_.flags & ~flag);
  };
  if (const auto *vision = std::get_if<VisionState>(&packet)) {
    attitude_.roll = vision->roll.value;
    attitude_.pitch = vision->pitch.value;
    attitude_.yaw = vision->yaw.value;
    set_flag(kAttFlagDetectBlue, vision->detect_color == DetectColor::blue);
    set_flag(kAttFlagResetTracker, vision->reset_tracker);
    set_flag(kAttFlagRuneEnable, vision->rune_enable);
    attitude_.flags |= kAttFlagHaveVision;
    attitude_.source = 0x5AU;
    attitude_updated = true;
  } else if (const auto *gimbal = std::get_if<GimbalState>(&packet)) {
    attitude_.gimbal_roll = gimbal->roll.value;
    attitude_.gimbal_pitch = gimbal->pitch.value;
    attitude_.small_yaw_abs = gimbal->small_yaw_abs.value;
    attitude_.big_yaw_abs = gimbal->big_yaw_abs.value;
    attitude_.small_yaw_rel = gimbal->small_yaw_rel.value;
    set_flag(kAttFlagSmallYawReady, gimbal->small_yaw_ready);
    attitude_.flags |= kAttFlagHaveGimbal;
    attitude_.source = 0x5EU;
    attitude_updated = true;
  } else if (const auto *hp = std::get_if<AllRobotHp>(&packet)) {
    const std::uint16_t values[16] = {
        hp->red_1_robot_hp,  hp->red_2_robot_hp,   hp->red_3_robot_hp,
        hp->red_4_robot_hp,  hp->red_5_robot_hp,   hp->red_7_robot_hp,
        hp->red_outpost_hp,  hp->red_base_hp,      hp->blue_1_robot_hp,
        hp->blue_2_robot_hp, hp->blue_3_robot_hp,  hp->blue_4_robot_hp,
        hp->blue_5_robot_hp, hp->blue_7_robot_hp,  hp->blue_outpost_hp,
        hp->blue_base_hp};
    for (std::size_t i = 0U; i < 16U; ++i) {
      referee_.robot_hp[i] = values[i];
    }
    referee_.valid_mask |= kRefValidHp;
  } else if (const auto *game = std::get_if<GameStatus>(&packet)) {
    referee_.game_progress = game->game_progress;
    referee_.stage_remain_time = game->stage_remain_time_seconds;
    referee_.valid_mask |= kRefValidGame;
  } else if (const auto *robot = std::get_if<RobotStatus>(&packet)) {
    referee_.robot_id = robot->robot_id;
    referee_.current_hp = robot->current_hp;
    referee_.shooter_heat = robot->shooter_heat;
    referee_.team_color = robot->team_color == TeamColor::blue ? 1U : 0U;
    referee_.is_attacked = robot->is_attacked ? 1U : 0U;
    referee_.valid_mask |= kRefValidRobot;
  } else {
    return;
  }
  if (attitude_updated) {
    attitude_.rx_mono_ns = mono;
    attitude_.rx_real_ns = real;
    ring_push(region.ring, attitude_);
    ++counters_.attitude_samples;
    return;
  }
  referee_.rx_mono_ns = mono;
  referee_.update_id += 1U;
  seqlock_write(region.referee, referee_);
}

void ShmVisionLink::send_clear(BridgeCore &core, const BridgeCore::TimePoint now) {
  const VisionTarget clear{false, false, 0U, 0U, {0.0F}, {0.0F}, {0.0F},
                           {0.0F}, {0.0F}, {0.0F}, {0.0F}, {0.0F},
                           {0.0F}, {0.0F}, {0.0F}, {0.0F}};
  if (core.handle_vision_target(clear, now)) {
    ++counters_.clear_sent;
  }
  clear_pending_ = false;
}

void ShmVisionLink::poll(BridgeCore &core, const BridgeCore::TimePoint now,
                         const bool bridge_active) {
  if (bridge_active) {
    header_beat(b2v_->get().header);
  }
  const V2bRegion &v2b = v2b_->get();
  const std::uint64_t now_ns = now_mono_ns();

  const bool header_ok = header_check(v2b.header, kMagicV2b,
                                      static_cast<std::uint32_t>(sizeof(V2bRegion))) ==
                         HeaderCheck::ok;
  const bool alive =
      header_ok && header_alive(v2b.header, now_ns, config_.heartbeat_timeout_ns);
  vision_alive_ = alive;

  if (!alive) {
    // Vision gone: stop 0xA5, one "not tracking, not firing" fallback. 0xA6 is
    // never zero-filled (it would swing the gimbal).
    if (clear_pending_) {
      send_clear(core, now);
    }
    return;
  }

  const std::uint64_t epoch = v2b.header.epoch.load(std::memory_order_acquire);
  if (!last_epoch_ || *last_epoch_ != epoch) {
    last_epoch_ = epoch;
    last_cmd_id_.reset(); // new vision session: ids restart
    last_selected_id_ = 0U;
  }

  V2bCommand cmd;
  if (!seqlock_read(v2b.cmd, cmd)) {
    ++counters_.read_failures;
    return;
  }

  const bool is_new = cmd.cmd_id != 0U && (!last_cmd_id_ || *last_cmd_id_ != cmd.cmd_id);
  const bool fresh =
      static_cast<std::int64_t>(now_ns - cmd.stamp_mono_ns) <= config_.command_timeout_ns;

  if (is_new) {
    last_cmd_id_ = cmd.cmd_id;
    if (!fresh) {
      ++counters_.stale_cmds;
    } else if (cmd.kind == kCmdKindVision) {
      if (!all_finite(cmd.f, 12U)) {
        ++counters_.invalid_cmds;
      } else {
        const bool tracking = (cmd.bits & kVisionBitTracking) != 0U;
        const bool allow_fire = (cmd.bits & kVisionBitAllowFire) != 0U;
        const VisionTarget target{
            tracking, allow_fire,
            static_cast<std::uint8_t>((cmd.bits >> 2U) & 7U),
            static_cast<std::uint8_t>((cmd.bits >> 5U) & 7U),
            {cmd.f[0]}, {cmd.f[1]}, {cmd.f[2]}, {cmd.f[3]},
            {cmd.f[4]}, {cmd.f[5]}, {cmd.f[6]}, {cmd.f[7]},
            {cmd.f[8]}, {cmd.f[9]}, {cmd.f[10]}, {cmd.f[11]}};
        if (core.handle_vision_target(target, now)) {
          ++counters_.vision_sent;
          clear_pending_ = tracking || allow_fire;
        }
      }
    } else if (cmd.kind == kCmdKindRune) {
      if (!all_finite(cmd.f, 5U)) {
        ++counters_.invalid_cmds;
      } else {
        const RuneCommand rune{{cmd.f[0]}, {cmd.f[1]}, {cmd.f[2]},
                               {cmd.f[3]}, {cmd.f[4]},
                               (cmd.bits & kRuneBitFireAdvice) != 0U};
        if (core.handle_rune_command(rune, now)) {
          ++counters_.rune_sent;
        }
      }
    } else if (cmd.kind != kCmdKindNone) {
      ++counters_.invalid_cmds;
    }
  } else if (!fresh && clear_pending_) {
    // Heartbeat alive but the vision process stopped producing commands.
    send_clear(core, now);
  }
}

std::optional<SelectedTargetShm> ShmVisionLink::take_selected_target() {
  if (!vision_alive_) {
    return std::nullopt;
  }
  SelectedTargetShm selected;
  if (!seqlock_read(v2b_->get().selected, selected)) {
    ++counters_.read_failures;
    return std::nullopt;
  }
  if (selected.update_id == 0U || selected.update_id == last_selected_id_) {
    return std::nullopt;
  }
  last_selected_id_ = selected.update_id;
  return selected;
}

} // namespace sentry_hardware_bridge
