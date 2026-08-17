// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <deque>
#include <limits>
#include <string>
#include <termios.h>
#include <unistd.h>
#include <variant>
#include <vector>

#include <gtest/gtest.h>
#include <pty.h>

#include "../src/posix_transport_internal.hpp"
#include "sentry_hardware_bridge/bridge_core.hpp"
#include "sentry_hardware_bridge/runtime_config.hpp"
#include "sentry_hardware_bridge/transport.hpp"

namespace {
using sentry_hardware_bridge::BenchOptions;
using sentry_hardware_bridge::FrameTransport;
using sentry_hardware_bridge::TransportError;
using sentry_hardware_bridge::TransportErrorCode;

struct PtyPair {
  int master{-1};
  int slave{-1};
  std::string slave_path;

  PtyPair() {
    std::array<char, 128> name{};
    if (::openpty(&master, &slave, name.data(), nullptr, nullptr) == 0) {
      slave_path = name.data();
    }
  }
  ~PtyPair() {
    if (master >= 0) {
      ::close(master);
    }
    if (slave >= 0) {
      ::close(slave);
    }
  }
};

class FakeClock final : public sentry_hardware_bridge::detail::TransportClock {
public:
  TimePoint now() const override { return current; }
  void advance(const std::chrono::milliseconds amount) { current += amount; }

  TimePoint current{};
};

class ScriptedSyscalls final
    : public sentry_hardware_bridge::detail::PosixSyscalls {
public:
  enum class PollStep : std::uint8_t { interrupt, writable };

  ssize_t write(int, const void *, const std::size_t size) override {
    if (writable) {
      return static_cast<ssize_t>(size);
    }
    errno = EAGAIN;
    return -1;
  }
  int poll(struct pollfd *events, nfds_t, const int timeout) override {
    poll_timeouts.push_back(timeout);
    const auto step =
        poll_steps.empty() ? PollStep::interrupt : poll_steps.front();
    if (!poll_steps.empty()) {
      poll_steps.pop_front();
    }
    if (step == PollStep::writable) {
      writable = true;
      events->revents = POLLOUT;
      return 1;
    }
    clock->advance(interrupt_advance);
    errno = EINTR;
    return -1;
  }
  ssize_t read(int, void *, std::size_t) override {
    errno = EAGAIN;
    return -1;
  }
  int close(int) override {
    closed = true;
    return 0;
  }

  FakeClock *clock{nullptr};
  std::deque<PollStep> poll_steps;
  std::vector<int> poll_timeouts;
  std::chrono::milliseconds interrupt_advance{1};
  bool writable{false};
  bool closed{false};
};

TEST(PosixTransport, ConfiguresPtyAndRejectsSecondWriter) {
  // Given: an actual PTY slave and a valid bounded bench configuration.
  PtyPair pty;
  ASSERT_GE(pty.master, 0);
  const auto config_result = sentry_hardware_bridge::make_bench_config(
      BenchOptions{pty.slave_path, 0.1, 0.4, 0.8});
  const auto &config =
      std::get<sentry_hardware_bridge::RuntimeConfig>(config_result);

  // When: two transports try to own the same serial endpoint.
  auto first = sentry_hardware_bridge::open_posix_serial(config);
  auto second = sentry_hardware_bridge::open_posix_serial(config);

  // Then: one owns 115200 8N1, the other locks out, and missing paths fail.
  ASSERT_TRUE(std::holds_alternative<std::unique_ptr<FrameTransport>>(first));
  ASSERT_TRUE(std::holds_alternative<TransportError>(second));
  EXPECT_EQ(std::get<TransportError>(second).code,
            TransportErrorCode::lock_failed);
  termios attributes{};
  ASSERT_EQ(::tcgetattr(pty.slave, &attributes), 0);
  EXPECT_EQ(::cfgetispeed(&attributes), B115200);
  EXPECT_EQ(::cfgetospeed(&attributes), B115200);
  EXPECT_EQ(attributes.c_cflag & CSIZE, CS8);
  EXPECT_EQ(attributes.c_cflag & PARENB, 0U);
  EXPECT_EQ(attributes.c_cflag & CSTOPB, 0U);
  const auto missing_config = sentry_hardware_bridge::make_bench_config(
      BenchOptions{"/dev/pts/999999", 0.1, 0.4, 0.8});
  const auto missing = sentry_hardware_bridge::open_posix_serial(
      std::get<sentry_hardware_bridge::RuntimeConfig>(missing_config));
  ASSERT_TRUE(std::holds_alternative<TransportError>(missing));
  EXPECT_EQ(std::get<TransportError>(missing).code,
            TransportErrorCode::open_failed);
}

TEST(PosixTransport, RetriesPollInterruptsWithinOriginalDeadline) {
  // Given: deterministic EINTR scripts ending in writable and timeout states.
  FakeClock success_clock;
  ScriptedSyscalls success_syscalls;
  success_syscalls.clock = &success_clock;
  success_syscalls.poll_steps = {ScriptedSyscalls::PollStep::interrupt,
                                 ScriptedSyscalls::PollStep::writable};
  auto success = sentry_hardware_bridge::detail::make_posix_transport_for_test(
      42, success_syscalls, success_clock);
  FakeClock timeout_clock;
  ScriptedSyscalls timeout_syscalls;
  timeout_syscalls.clock = &timeout_clock;
  timeout_syscalls.interrupt_advance = std::chrono::milliseconds(6);
  auto timeout = sentry_hardware_bridge::detail::make_posix_transport_for_test(
      43, timeout_syscalls, timeout_clock);
  FakeClock saturated_clock;
  ScriptedSyscalls saturated_syscalls;
  saturated_syscalls.clock = &saturated_clock;
  saturated_syscalls.poll_steps = {ScriptedSyscalls::PollStep::writable};
  auto saturated =
      sentry_hardware_bridge::detail::make_posix_transport_for_test(
          45, saturated_syscalls, saturated_clock);

  // When: writes poll through one interrupt or interrupts through the deadline.
  const auto success_result =
      success->write_frame({0xA4U}, std::chrono::milliseconds(10));
  const auto timeout_result =
      timeout->write_frame({0xA4U}, std::chrono::milliseconds(10));
  const auto saturated_result = saturated->write_frame(
      {0xA4U},
      std::chrono::milliseconds(static_cast<std::chrono::milliseconds::rep>(
                                    std::numeric_limits<int>::max()) +
                                1));
  FakeClock stop_clock;
  ScriptedSyscalls stop_syscalls;
  stop_syscalls.clock = &stop_clock;
  stop_syscalls.writable = true;
  auto stop_transport =
      sentry_hardware_bridge::detail::make_posix_transport_for_test(
          44, stop_syscalls, stop_clock);
  auto stop_config = std::get<sentry_hardware_bridge::RuntimeConfig>(
      sentry_hardware_bridge::make_bench_config(
          BenchOptions{"/dev/pts/1", 0.1, 0.4, 0.8}));
  sentry_hardware_bridge::BridgeCore core(std::move(stop_config),
                                          std::move(stop_transport));
  ASSERT_TRUE(core.start({}));
  stop_syscalls.writable = false;
  stop_syscalls.interrupt_advance = std::chrono::milliseconds(6);
  const sentry_hardware_bridge::ChassisTwist command{{0.1F}, {0.0F}, {0.0F},
                                                     {0.0F}, {0.0F}, {0.0F}};
  core.handle_command(command, {});

  // Then: success retries and timeout never resets the original deadline.
  EXPECT_FALSE(success_result.has_value());
  ASSERT_EQ(success_syscalls.poll_timeouts.size(), 2U);
  EXPECT_EQ(success_syscalls.poll_timeouts[0], 10);
  EXPECT_LT(success_syscalls.poll_timeouts[1],
            success_syscalls.poll_timeouts[0]);
  ASSERT_TRUE(timeout_result.has_value());
  EXPECT_EQ(timeout_result->code, TransportErrorCode::poll_timeout);
  ASSERT_EQ(timeout_syscalls.poll_timeouts.size(), 2U);
  EXPECT_EQ(timeout_syscalls.poll_timeouts[0], 10);
  EXPECT_LT(timeout_syscalls.poll_timeouts[1],
            timeout_syscalls.poll_timeouts[0]);
  EXPECT_FALSE(saturated_result.has_value());
  ASSERT_EQ(saturated_syscalls.poll_timeouts.size(), 1U);
  EXPECT_EQ(saturated_syscalls.poll_timeouts[0],
            std::numeric_limits<int>::max());
  const auto snapshot = core.snapshot();
  EXPECT_EQ(snapshot.state, sentry_hardware_bridge::BridgeState::stopped);
  EXPECT_EQ(snapshot.stop_reason,
            sentry_hardware_bridge::StopReason::command_write);
  EXPECT_EQ(snapshot.bridge.safety_zero_attempts, 1U);
  EXPECT_TRUE(stop_syscalls.closed);
}

} // namespace
