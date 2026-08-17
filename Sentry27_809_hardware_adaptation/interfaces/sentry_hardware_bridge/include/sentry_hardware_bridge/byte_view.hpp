// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef SENTRY_HARDWARE_BRIDGE__BYTE_VIEW_HPP_
#define SENTRY_HARDWARE_BRIDGE__BYTE_VIEW_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

namespace sentry_hardware_bridge {

struct ByteView {
  const std::uint8_t *data;
  std::size_t size;
};

inline ByteView view_of(const std::vector<std::uint8_t> &bytes) noexcept {
  return ByteView{bytes.data(), bytes.size()};
}

} // namespace sentry_hardware_bridge

#endif
