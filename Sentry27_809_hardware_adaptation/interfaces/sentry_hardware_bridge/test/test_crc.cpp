// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <cstdint>
#include <fstream>
#include <iterator>
#include <vector>

#include <gtest/gtest.h>

#include "sentry_hardware_bridge/crc.hpp"

namespace {

TEST(Crc16, ComputesFrozenVisionStateChecksum) {
  // Given: the first frozen Task 6 frame loaded independently of the working
  // directory.
  std::ifstream input(SENTRY_TEST_FIXTURE_PATH, std::ios::binary);
  const std::vector<std::uint8_t> container{
      std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
  ASSERT_GE(container.size(), 28U);

  // When: CRC is computed over all bytes except the two-byte checksum.
  const auto actual = sentry_hardware_bridge::crc16({container.data(), 26U});

  // Then: the independently hardcoded checksum bytes are reproduced.
  EXPECT_EQ(actual, 0x18FFU);
}

} // namespace
