// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
// Modified 2026 Thunder Team

#include "sentry_hardware_bridge/stream_parser.hpp"

#include <algorithm>
#include <utility>
#include <variant>

#include "sentry_hardware_bridge/byte_view.hpp"
#include "sentry_hardware_bridge/decoder.hpp"

namespace sentry_hardware_bridge {
namespace {

constexpr std::size_t kBufferCapacity = 4U * kMaximumFrameLength;

bool rx_kind(const PacketKind kind) {
  switch (kind) {
  case PacketKind::vision_state:
  case PacketKind::gimbal_state:
  case PacketKind::all_robot_hp:
  case PacketKind::game_status:
  case PacketKind::robot_status:
  case PacketKind::chassis_odom:
  case PacketKind::referee_self_ext:
  case PacketKind::ally_position:
  case PacketKind::field_event:
    return true;
  case PacketKind::vision_target:
  case PacketKind::chassis_twist:
  case PacketKind::rune_command:
  case PacketKind::robot_control:
  case PacketKind::unknown:
    return false;
  }
  return false;
}

bool tx_kind(const PacketKind kind) {
  switch (kind) {
  case PacketKind::vision_target:
  case PacketKind::chassis_twist:
  case PacketKind::rune_command:
  case PacketKind::robot_control:
    return true;
  case PacketKind::vision_state:
  case PacketKind::gimbal_state:
  case PacketKind::all_robot_hp:
  case PacketKind::game_status:
  case PacketKind::robot_status:
  case PacketKind::chassis_odom:
  case PacketKind::referee_self_ext:
  case PacketKind::ally_position:
  case PacketKind::field_event:
  case PacketKind::unknown:
    return false;
  }
  return false;
}

} // namespace

StreamParser::StreamParser(std::string schema_version)
    : schema_version_(std::move(schema_version)) {
  buffer_.reserve(kBufferCapacity);
}

std::vector<Packet> StreamParser::push(const std::vector<std::uint8_t> &bytes) {
  const std::size_t combined = buffer_.size() + bytes.size();
  if (combined > kBufferCapacity) {
    const std::size_t excess = combined - kBufferCapacity;
    const std::size_t from_buffer = std::min(excess, buffer_.size());
    buffer_.erase(buffer_.begin(),
                  buffer_.begin() + static_cast<std::ptrdiff_t>(from_buffer));
    counters_.overflow_bytes += excess;
    if (excess > from_buffer) {
      buffer_.insert(buffer_.end(),
                     bytes.begin() +
                         static_cast<std::ptrdiff_t>(excess - from_buffer),
                     bytes.end());
    } else {
      buffer_.insert(buffer_.end(), bytes.begin(), bytes.end());
    }
  } else {
    buffer_.insert(buffer_.end(), bytes.begin(), bytes.end());
  }

  std::vector<Packet> packets;
  while (!buffer_.empty()) {
    const PacketKind kind = packet_kind(buffer_.front());
    if (kind == PacketKind::unknown) {
      buffer_.erase(buffer_.begin());
      ++counters_.unknown_bytes;
      continue;
    }
    const std::size_t length = packet_length(kind);
    if (buffer_.size() < length) {
      break;
    }
    const std::vector<std::uint8_t> frame(
        buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(length));
    const auto decoded = decode(view_of(frame), schema_version_);
    if (std::holds_alternative<ProtocolError>(decoded)) {
      buffer_.erase(buffer_.begin());
      ++counters_.malformed_frames;
      continue;
    }
    buffer_.erase(buffer_.begin(),
                  buffer_.begin() + static_cast<std::ptrdiff_t>(length));
    if (tx_kind(kind)) {
      ++counters_.tx_echoes;
      continue;
    }
    if (rx_kind(kind)) {
      packets.push_back(std::get<Packet>(decoded));
      ++counters_.rx_frames;
    }
  }
  return packets;
}

void StreamParser::finish_truncated() {
  if (!buffer_.empty()) {
    ++counters_.truncated_frames;
    buffer_.clear();
  }
}

const ParserCounters &StreamParser::counters() const noexcept {
  return counters_;
}

std::size_t StreamParser::buffered_bytes() const noexcept {
  return buffer_.size();
}

} // namespace sentry_hardware_bridge
