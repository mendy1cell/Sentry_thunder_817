// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <atomic>
#include <cstring>
#include <chrono>
#include <cstdint>
#include <string>
#include <thread>
#include <unistd.h>

#include <gtest/gtest.h>

#include "sentry_hardware_bridge/shm_protocol.hpp"
#include "sentry_hardware_bridge/shm_region.hpp"

namespace {
using namespace sentry_shm;

std::string unique_name(const char *tag) {
  static std::atomic<int> counter{0};
  return std::string("/sentry_test_") + tag + "_" + std::to_string(::getpid()) +
         "_" + std::to_string(counter++);
}

AttitudeSample sample_with(const float yaw) {
  AttitudeSample s{};
  s.yaw = yaw;
  s.rx_mono_ns = static_cast<std::uint64_t>(yaw) * 1000U;
  return s;
}

TEST(ShmProtocol, SeqlockSingleThreadWriteThenReadMatches) {
  Seqlocked<V2bCommand> lock{};
  V2bCommand in{};
  in.cmd_id = 7U;
  in.stamp_mono_ns = 123456789U;
  in.kind = kCmdKindVision;
  in.bits = pack_vision_bits(true, true, 5U, 3U);
  for (int i = 0; i < 12; ++i) {
    in.f[i] = 1.5F * static_cast<float>(i);
  }
  seqlock_write(lock, in);
  EXPECT_EQ(lock.seq.load() % 2U, 0U);
  V2bCommand out{};
  ASSERT_TRUE(seqlock_read(lock, out));
  EXPECT_EQ(std::memcmp(&in, &out, sizeof(in)), 0);
}

TEST(ShmProtocol, OddSequenceMakesReaderRetryThenSucceedsOrGivesUp) {
  Seqlocked<V2bCommand> lock{};
  V2bCommand in{};
  in.cmd_id = 9U;
  seqlock_write(lock, in);
  V2bCommand out{};

  // Writer stuck in the middle of a write: bounded retries, then failure,
  // and the output stays untouched.
  const auto token = seqlock_write_begin(lock);
  EXPECT_EQ(lock.seq.load() % 2U, 1U);
  out.cmd_id = 1234U;
  EXPECT_FALSE(seqlock_read(lock, out, 50));
  EXPECT_EQ(out.cmd_id, 1234U);

  // Writer finishes while the reader is retrying: the reader gets the value.
  std::thread finisher([&lock, token] {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    seqlock_write_end(lock, token);
  });
  bool ok = false;
  for (int round = 0; round < 100000 && !ok; ++round) {
    ok = seqlock_read(lock, out, 1000);
  }
  finisher.join();
  EXPECT_TRUE(ok);
  EXPECT_EQ(out.cmd_id, 9U);
}

TEST(ShmProtocol, RingWrapsPast64AndRejectsOverwrittenIndices) {
  auto ring = std::make_unique<AttitudeRing>();
  std::memset(static_cast<void *>(ring.get()), 0, sizeof(AttitudeRing));
  AttitudeSample out{};
  EXPECT_FALSE(ring_latest(*ring, out));
  for (int i = 1; i <= 150; ++i) {
    EXPECT_EQ(ring_push(*ring, sample_with(static_cast<float>(i))),
              static_cast<std::uint64_t>(i));
  }
  EXPECT_EQ(ring_count(*ring), 150U);
  ASSERT_TRUE(ring_latest(*ring, out));
  EXPECT_EQ(out.index, 150U);
  EXPECT_FLOAT_EQ(out.yaw, 150.0F);
  for (std::uint64_t index = 87U; index <= 150U; ++index) { // newest 64
    ASSERT_TRUE(ring_read(*ring, index, out)) << index;
    EXPECT_EQ(out.index, index);
    EXPECT_FLOAT_EQ(out.yaw, static_cast<float>(index));
  }
  EXPECT_FALSE(ring_read(*ring, 86U, out)); // overwritten
  EXPECT_FALSE(ring_read(*ring, 1U, out));
  EXPECT_FALSE(ring_read(*ring, 151U, out)); // not written yet
  EXPECT_FALSE(ring_read(*ring, 0U, out));
}

TEST(ShmProtocol, HeaderRejectsWrongMagicVersionAndSize) {
  ShmHeader h{};
  header_init(h, kMagicV2b, 248U);
  EXPECT_EQ(header_check(h, kMagicV2b, 248U), HeaderCheck::ok);
  EXPECT_EQ(header_check(h, kMagicB2v, 248U), HeaderCheck::bad_magic);
  EXPECT_EQ(header_check(h, kMagicV2b, 256U), HeaderCheck::bad_size);
  h.version = kShmProtocolVersion + 1U;
  EXPECT_EQ(header_check(h, kMagicV2b, 248U), HeaderCheck::bad_version);
}

TEST(ShmProtocol, RegionCreateAttachRejectsMismatchAndUnlinksOnExit) {
  const auto name = unique_name("region");
  std::string error;
  {
    auto writer = ShmWriter<V2bRegion>::create(name, kMagicV2b, error);
    ASSERT_NE(writer, nullptr) << error;
    // Wrong magic expectation and wrong region type are both rejected.
    EXPECT_EQ(ShmReader<V2bRegion>::attach(name, kMagicB2v, error), nullptr);
    EXPECT_EQ(ShmReader<B2vRegion>::attach(name, kMagicB2v, error), nullptr);
    // A version mismatch written by a foreign writer is rejected too.
    writer->get().header.version = 99U;
    EXPECT_EQ(ShmReader<V2bRegion>::attach(name, kMagicV2b, error), nullptr);
    writer->get().header.version = kShmProtocolVersion;
    auto reader = ShmReader<V2bRegion>::attach(name, kMagicV2b, error);
    ASSERT_NE(reader, nullptr) << error;
    V2bCommand cmd{};
    cmd.cmd_id = 42U;
    seqlock_write(writer->get().cmd, cmd);
    V2bCommand seen{};
    ASSERT_TRUE(seqlock_read(reader->get().cmd, seen));
    EXPECT_EQ(seen.cmd_id, 42U);
  }
  EXPECT_EQ(ShmReader<V2bRegion>::attach(name, kMagicV2b, error), nullptr);
}

// Writer fills every field of the payload with one counter value; a reader
// that ever sees two different values has read a torn copy.
struct StressPayload {
  std::uint64_t v[16];
};

TEST(ShmProtocol, TwoThreadStressNeverSeesTornReads) {
  Seqlocked<StressPayload> lock{};
  std::atomic<bool> stop{false};
  std::thread writer([&] {
    std::uint64_t counter = 0U;
    while (!stop.load(std::memory_order_relaxed)) {
      ++counter;
      StressPayload p;
      for (auto &x : p.v) {
        x = counter;
      }
      seqlock_write(lock, p);
    }
  });
  std::uint64_t reads = 0U;
  std::uint64_t torn = 0U;
  std::uint64_t last = 0U;
  std::uint64_t regressions = 0U;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < deadline) {
    StressPayload p;
    if (!seqlock_read(lock, p)) {
      continue;
    }
    ++reads;
    for (const auto x : p.v) {
      if (x != p.v[0]) {
        ++torn;
        break;
      }
    }
    if (p.v[0] < last) {
      ++regressions;
    }
    last = p.v[0];
  }
  stop = true;
  writer.join();
  EXPECT_GT(reads, 1000U);
  EXPECT_EQ(torn, 0U);
  EXPECT_EQ(regressions, 0U);
}

TEST(ShmProtocol, RingStressReadersNeverSeeTornSamples) {
  auto ring = std::make_unique<AttitudeRing>();
  std::memset(static_cast<void *>(ring.get()), 0, sizeof(AttitudeRing));
  std::atomic<bool> stop{false};
  std::thread writer([&] {
    float i = 0.0F;
    while (!stop.load(std::memory_order_relaxed)) {
      i += 1.0F;
      AttitudeSample s{};
      s.roll = s.pitch = s.yaw = s.gimbal_roll = s.gimbal_pitch = s.small_yaw_abs = i;
      s.big_yaw_abs = s.small_yaw_rel = i;
      ring_push(*ring, s);
    }
  });
  std::uint64_t torn = 0U;
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
  while (std::chrono::steady_clock::now() < deadline) {
    AttitudeSample s;
    if (ring_latest(*ring, s) &&
        (s.roll != s.yaw || s.pitch != s.yaw || s.small_yaw_rel != s.yaw ||
         static_cast<float>(s.index) != s.yaw)) {
      ++torn;
    }
  }
  stop = true;
  writer.join();
  EXPECT_EQ(torn, 0U);
}

} // namespace
