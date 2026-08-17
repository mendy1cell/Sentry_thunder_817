// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef SENTRY_HARDWARE_BRIDGE__DECODER_HPP_
#define SENTRY_HARDWARE_BRIDGE__DECODER_HPP_

#include <string_view>

#include "sentry_hardware_bridge/byte_view.hpp"
#include "sentry_hardware_bridge/packets.hpp"

namespace sentry_hardware_bridge {

DecodeResult decode(ByteView frame, std::string_view schema_version) noexcept;

}

#endif
