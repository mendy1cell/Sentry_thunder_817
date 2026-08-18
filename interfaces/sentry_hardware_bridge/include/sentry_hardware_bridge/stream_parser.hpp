// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef SENTRY_HARDWARE_BRIDGE__STREAM_PARSER_HPP_
#define SENTRY_HARDWARE_BRIDGE__STREAM_PARSER_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "sentry_hardware_bridge/packets.hpp"

namespace sentry_hardware_bridge {

struct ParserCounters {
  std::uint64_t rx_frames{0U};
  std::uint64_t malformed_frames{0U};
  std::uint64_t unknown_bytes{0U};
  std::uint64_t tx_echoes{0U};
  std::uint64_t truncated_frames{0U};
  std::uint64_t overflow_bytes{0U};
};

class StreamParser {
public:
  explicit StreamParser(std::string schema_version);
  std::vector<Packet> push(const std::vector<std::uint8_t> &bytes);
  void finish_truncated();
  const ParserCounters &counters() const noexcept;
  std::size_t buffered_bytes() const noexcept;

private:
  std::string schema_version_;
  std::vector<std::uint8_t> buffer_;
  ParserCounters counters_;
};

} // namespace sentry_hardware_bridge

#endif
