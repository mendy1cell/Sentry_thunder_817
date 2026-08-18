// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include "sentry_hardware_bridge/encoder.hpp"

#include <array>
#include <string_view>
#include <utility>

#include "encode_internal.hpp"

namespace sentry_hardware_bridge {
namespace {

struct BoundedValue {
  const float value;
  const ComponentLimit &limit;
  const std::string_view field;
};

} // namespace

EncodeResult encode(const ChassisTwist &packet, const CommandLimits &limits,
                    const std::string_view schema_version) {
  constexpr PacketKind kind = PacketKind::chassis_twist;
  if (!detail::version_supported(schema_version)) {
    return detail::encode_error(ProtocolErrorCode::unsupported_version, kind,
                                "schema_version",
                                "schema version is not supported");
  }
  const std::array<BoundedValue, 6U> values{
      {{packet.linear_x.value, limits.linear_x, "linear_x"},
       {packet.linear_y.value, limits.linear_y, "linear_y"},
       {packet.linear_z.value, limits.linear_z, "linear_z"},
       {packet.angular_x.value, limits.angular_x, "angular_x"},
       {packet.angular_y.value, limits.angular_y, "angular_y"},
       {packet.angular_z.value, limits.angular_z, "angular_z"}}};
  for (const auto &bounded : values) {
    if (!detail::finite(bounded.limit.minimum) ||
        !detail::finite(bounded.limit.maximum) ||
        bounded.limit.minimum > bounded.limit.maximum) {
      return detail::encode_error(ProtocolErrorCode::out_of_range, kind,
                                  bounded.field,
                                  "command limit must be finite and ordered");
    }
    if (!detail::finite(bounded.value)) {
      return detail::encode_error(ProtocolErrorCode::nonfinite_value, kind,
                                  bounded.field,
                                  "command value must be finite");
    }
    if (bounded.value < bounded.limit.minimum ||
        bounded.value > bounded.limit.maximum) {
      return detail::encode_error(ProtocolErrorCode::out_of_range, kind,
                                  bounded.field,
                                  "command value exceeds supplied limit");
    }
  }
  auto bytes = detail::frame_for(kind);
  for (std::size_t index = 0U; index < values.size(); ++index) {
    detail::write_f32(bytes, 1U + index * 4U, values[index].value);
  }
  return detail::finish(std::move(bytes));
}

EncodeResult encode_watchdog_zero(const std::string_view schema_version) {
  constexpr PacketKind kind = PacketKind::chassis_twist;
  if (!detail::version_supported(schema_version)) {
    return detail::encode_error(ProtocolErrorCode::unsupported_version, kind,
                                "schema_version",
                                "schema version is not supported");
  }
  auto bytes = detail::frame_for(kind);
  for (std::size_t index = 0U; index < 6U; ++index) {
    detail::write_f32(bytes, 1U + index * 4U, 0.0F);
  }
  return detail::finish(std::move(bytes));
}

} // namespace sentry_hardware_bridge
