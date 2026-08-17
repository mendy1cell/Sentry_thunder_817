// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef SENTRY_HARDWARE_BRIDGE__TRANSPORT_HPP_
#define SENTRY_HARDWARE_BRIDGE__TRANSPORT_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <variant>
#include <vector>

#include "sentry_hardware_bridge/runtime_config.hpp"

namespace sentry_hardware_bridge {

enum class TransportErrorCode : std::uint8_t {
  invalid_identity,
  identity_changed,
  open_failed,
  lock_failed,
  configure_failed,
  poll_timeout,
  write_failed,
  read_failed,
  disconnected
};

struct TransportError {
  const TransportErrorCode code;
  const int system_error;
};

using ReadResult = std::variant<std::vector<std::uint8_t>, TransportError>;

class FrameTransport {
public:
  virtual ~FrameTransport() = default;
  virtual std::optional<TransportError>
  write_frame(const std::vector<std::uint8_t> &frame,
              std::chrono::milliseconds timeout) = 0;
  virtual ReadResult read_available() = 0;
  virtual void close() noexcept = 0;
  virtual bool is_open() const noexcept = 0;
};

using TransportOpenResult =
    std::variant<std::unique_ptr<FrameTransport>, TransportError>;

TransportOpenResult open_posix_serial(const RuntimeConfig &config);

} // namespace sentry_hardware_bridge

#endif
