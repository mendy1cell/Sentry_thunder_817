#ifndef SENTRY_HARDWARE_BRIDGE__SRC__DECODE_INTERNAL_HPP_
#define SENTRY_HARDWARE_BRIDGE__SRC__DECODE_INTERNAL_HPP_

#include <initializer_list>
#include <optional>
#include <utility>

#include "sentry_hardware_bridge/decoder.hpp"

namespace sentry_hardware_bridge::detail {

using FloatField = std::pair<std::size_t, const char *>;

std::optional<ProtocolError>
validate_finite(ByteView frame, PacketKind kind,
                std::initializer_list<FloatField> fields) noexcept;
DecodeResult decode_rx(ByteView frame, PacketKind kind) noexcept;
DecodeResult decode_tx(ByteView frame, PacketKind kind) noexcept;

} // namespace sentry_hardware_bridge::detail

#endif
