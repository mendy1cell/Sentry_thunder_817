// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef SENTRY_HARDWARE_BRIDGE__ENCODER_HPP_
#define SENTRY_HARDWARE_BRIDGE__ENCODER_HPP_

#include <string_view>
#include <variant>
#include <vector>

#include "sentry_hardware_bridge/packets.hpp"

namespace sentry_hardware_bridge {

struct ComponentLimit {
  const float minimum;
  const float maximum;
};

struct CommandLimits {
  const ComponentLimit linear_x;
  const ComponentLimit linear_y;
  const ComponentLimit linear_z;
  const ComponentLimit angular_x;
  const ComponentLimit angular_y;
  const ComponentLimit angular_z;
};

struct EncodedFrame {
  const std::vector<std::uint8_t> bytes;
};

using EncodeResult = std::variant<EncodedFrame, ProtocolError>;

EncodeResult encode(const VisionTarget &packet,
                    std::string_view schema_version);
EncodeResult encode(const ChassisTwist &packet, const CommandLimits &limits,
                    std::string_view schema_version);
EncodeResult encode(const RuneCommand &packet, std::string_view schema_version);
EncodeResult encode(const RobotControl &packet,
                    std::string_view schema_version);
EncodeResult encode_watchdog_zero(std::string_view schema_version);

} // namespace sentry_hardware_bridge

#endif
