// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <array>
#include <chrono>
#include <fcntl.h>
#include <filesystem>
#include <map>
#include <set>
#include <string>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>
#include <variant>
#include <vector>

#include <gtest/gtest.h>
#include <pty.h>

#include "../src/posix_transport_internal.hpp"
#include "sentry_hardware_bridge/runtime_config.hpp"
#include "sentry_hardware_bridge/transport.hpp"

namespace {
using sentry_hardware_bridge::BenchOptions;
using sentry_hardware_bridge::FrameTransport;
using sentry_hardware_bridge::RuntimeConfig;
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

class FakeDeviceFilesystem final
    : public sentry_hardware_bridge::detail::DeviceFilesystem {
public:
  std::optional<std::string> canonical(const std::string &path) override {
    const auto mapped = canonical_overrides.find(path);
    if (mapped != canonical_overrides.end()) {
      return mapped->second;
    }
    std::error_code filesystem_error;
    const auto resolved = std::filesystem::canonical(path, filesystem_error);
    if (filesystem_error) {
      return std::nullopt;
    }
    return resolved.string();
  }
  bool stat(const std::string &path, struct stat &attributes) override {
    return ::stat(path.c_str(), &attributes) == 0;
  }
  bool lstat(const std::string &path, struct stat &attributes) override {
    if (forced_symlinks.count(path) != 0U) {
      attributes = {};
      attributes.st_mode = static_cast<mode_t>(S_IFLNK | 0777);
      return true;
    }
    return ::lstat(path.c_str(), &attributes) == 0;
  }
  bool tty_identity_matches(const std::string &,
                            const sentry_hardware_bridge::DeviceIdentity &)
      override {
    return tty_identity_result;
  }
  bool char_device_identity_matches(
      const dev_t, const sentry_hardware_bridge::DeviceIdentity &) override {
    ++char_identity_walks;
    return char_identity_result;
  }
  int open(const std::string &path, const int flags) override {
    opened_paths.push_back(path);
    return ::open(path.c_str(), flags);
  }
  bool fstat(const int descriptor, struct stat &attributes) override {
    if (::fstat(descriptor, &attributes) != 0) {
      return false;
    }
    attributes.st_ino += static_cast<ino_t>(reported_inode_shift);
    return true;
  }
  void close(const int descriptor) override { ::close(descriptor); }

  std::map<std::string, std::string> canonical_overrides;
  std::set<std::string> forced_symlinks;
  bool tty_identity_result{true};
  bool char_identity_result{true};
  int reported_inode_shift{0};
  int char_identity_walks{0};
  std::vector<std::string> opened_paths;
};

constexpr const char *kByIdLink =
    "/dev/serial/by-id/usb-Synthetic_MCU_TEST001-if00";

RuntimeConfig hardware_config() {
  return {sentry_hardware_bridge::BridgeMode::hardware_smoke,
          kByIdLink,
          std::chrono::milliseconds(200),
          {{-0.4F, 0.4F},
           {-0.4F, 0.4F},
           {-0.4F, 0.4F},
           {-0.8F, 0.8F},
           {-0.8F, 0.8F},
           {-0.8F, 0.8F}},
          std::string(sentry_hardware_bridge::kSupportedSchemaVersion),
          {"0483", "5740", "TEST001"}};
}

void map_by_id_to_pty(FakeDeviceFilesystem &filesystem,
                      const PtyPair &pty) {
  filesystem.canonical_overrides.emplace(kByIdLink, pty.slave_path);
  filesystem.forced_symlinks.insert(kByIdLink);
}

TEST(PosixIdentity, OpensCanonicalTargetAndAcceptsStableIdentity) {
  // Given: a validated by-id link whose canonical target is a real PTY.
  PtyPair pty;
  ASSERT_GE(pty.master, 0);
  FakeDeviceFilesystem filesystem;
  map_by_id_to_pty(filesystem, pty);

  // When: the validated device is opened.
  auto opened = sentry_hardware_bridge::detail::open_posix_serial_with(
      hardware_config(), filesystem);

  // Then: the canonical target (not the symlink string) is opened, the
  // post-open sysfs re-walk confirms the identity, and the transport owns
  // the configured 115200 8N1 endpoint.
  ASSERT_TRUE(std::holds_alternative<std::unique_ptr<FrameTransport>>(opened))
      << "stable identity must not fail closed";
  ASSERT_EQ(filesystem.opened_paths.size(), 1U);
  EXPECT_EQ(filesystem.opened_paths.front(), pty.slave_path);
  EXPECT_NE(filesystem.opened_paths.front(), kByIdLink);
  EXPECT_EQ(filesystem.char_identity_walks, 1);
  termios attributes{};
  ASSERT_EQ(::tcgetattr(pty.slave, &attributes), 0);
  EXPECT_EQ(::cfgetispeed(&attributes), B115200);
  EXPECT_EQ(::cfgetospeed(&attributes), B115200);
}

TEST(PosixIdentity, FailsClosedWhenDeviceSwapsBetweenValidateAndOpen) {
  // Given: a by-id link validated against one PTY node, after which the
  // device node is rebound (post-open fstat reports a different inode).
  PtyPair pty;
  ASSERT_GE(pty.master, 0);
  FakeDeviceFilesystem filesystem;
  map_by_id_to_pty(filesystem, pty);
  filesystem.reported_inode_shift = 1;

  // When: the swapped endpoint is opened.
  auto opened = sentry_hardware_bridge::detail::open_posix_serial_with(
      hardware_config(), filesystem);

  // Then: the open fails closed with the identity_changed error.
  ASSERT_TRUE(std::holds_alternative<TransportError>(opened));
  EXPECT_EQ(std::get<TransportError>(opened).code,
            TransportErrorCode::identity_changed);
}

TEST(PosixIdentity, FailsClosedWhenCharDeviceIdentityChangesAfterOpen) {
  // Given: a by-id link whose post-open sysfs re-walk reports a different
  // device (vid/pid/serial no longer match the validated identity).
  PtyPair pty;
  ASSERT_GE(pty.master, 0);
  FakeDeviceFilesystem filesystem;
  map_by_id_to_pty(filesystem, pty);
  filesystem.char_identity_result = false;

  // When: the reassigned endpoint is opened.
  auto opened = sentry_hardware_bridge::detail::open_posix_serial_with(
      hardware_config(), filesystem);

  // Then: the open fails closed with the identity_changed error.
  ASSERT_TRUE(std::holds_alternative<TransportError>(opened));
  EXPECT_EQ(std::get<TransportError>(opened).code,
            TransportErrorCode::identity_changed);
}

TEST(PosixIdentity, BenchLoopbackSkipsSysfsIdentityRewalk) {
  // Given: a bench PTY endpoint (no idVendor/idProduct/serial in sysfs).
  PtyPair pty;
  ASSERT_GE(pty.master, 0);
  FakeDeviceFilesystem filesystem;
  filesystem.char_identity_result = false;
  const auto config_result = sentry_hardware_bridge::make_bench_config(
      BenchOptions{pty.slave_path, 0.1, 0.4, 0.8});
  const auto &config = std::get<RuntimeConfig>(config_result);

  // When: the bench endpoint is opened.
  auto opened = sentry_hardware_bridge::detail::open_posix_serial_with(
      config, filesystem);

  // Then: the bench path stays open (the char-device identity re-walk is
  // scoped to the by-id path only) and never consults sysfs.
  ASSERT_TRUE(std::holds_alternative<std::unique_ptr<FrameTransport>>(opened))
      << "bench PTY open must keep working";
  EXPECT_EQ(filesystem.char_identity_walks, 0);
  EXPECT_EQ(filesystem.opened_paths.size(), 1U);
  EXPECT_EQ(filesystem.opened_paths.front(), pty.slave_path);
}

} // namespace
