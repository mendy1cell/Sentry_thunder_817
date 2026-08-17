#ifndef SENTRY_HARDWARE_BRIDGE__SRC__ENCODE_INTERNAL_HPP_
#define SENTRY_HARDWARE_BRIDGE__SRC__ENCODE_INTERNAL_HPP_

#include <cstddef>
#include <string_view>
#include <vector>

#include "sentry_hardware_bridge/encoder.hpp"

namespace sentry_hardware_bridge::detail {

ProtocolError encode_error(ProtocolErrorCode code, PacketKind kind,
                           std::string_view field,
                           std::string_view context) noexcept;
bool version_supported(std::string_view schema_version) noexcept;
bool finite(float value) noexcept;
std::vector<std::uint8_t> frame_for(PacketKind kind);
void write_f32(std::vector<std::uint8_t> &bytes, std::size_t offset,
               float value) noexcept;
EncodedFrame finish(std::vector<std::uint8_t> bytes);

} // namespace sentry_hardware_bridge::detail

#endif
