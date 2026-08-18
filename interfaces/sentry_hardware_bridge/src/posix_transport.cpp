// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include "sentry_hardware_bridge/transport.hpp"

#include <array>
#include <cerrno>
#include <fcntl.h>
#include <filesystem>
#include <limits>
#include <poll.h>
#include <string>
#include <sys/file.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>
#include <variant>

#include "posix_transport_internal.hpp"
#include "sentry_hardware_bridge/packets.hpp"

namespace sentry_hardware_bridge {
namespace {

constexpr std::size_t kReadCapacity = 4U * kMaximumFrameLength;

TransportError error(const TransportErrorCode code) { return {code, errno}; }

class SystemPosixSyscalls final : public detail::PosixSyscalls {
public:
  ssize_t write(const int descriptor, const void *data,
                const std::size_t size) override {
    return ::write(descriptor, data, size);
  }
  int poll(struct pollfd *events, const nfds_t count,
           const int timeout) override {
    return ::poll(events, count, timeout);
  }
  ssize_t read(const int descriptor, void *data,
               const std::size_t size) override {
    return ::read(descriptor, data, size);
  }
  int close(const int descriptor) override { return ::close(descriptor); }
};

class SystemTransportClock final : public detail::TransportClock {
public:
  TimePoint now() const override { return std::chrono::steady_clock::now(); }
};

SystemPosixSyscalls system_syscalls;
SystemTransportClock system_clock;

struct ValidatedDevice {
  std::string target;
  struct stat attributes{};
};

std::variant<ValidatedDevice, TransportError>
validate_device(const RuntimeConfig &config,
                 detail::DeviceFilesystem &filesystem) {
  const std::filesystem::path requested(config.device_path);
  if (!requested.is_absolute() || requested.lexically_normal() != requested ||
      config.device_path.find_first_of("*?[") != std::string::npos) {
    return error(TransportErrorCode::invalid_identity);
  }
  const auto target = filesystem.canonical(config.device_path);
  if (!target) {
    return error(TransportErrorCode::open_failed);
  }
  struct stat attributes {};
  if (!filesystem.stat(*target, attributes) ||
      !S_ISCHR(attributes.st_mode)) {
    return error(TransportErrorCode::invalid_identity);
  }
  if (config.mode == BridgeMode::bench_loopback) {
    if (target->rfind("/dev/pts/", 0U) != 0U ||
        *target != config.device_path) {
      return error(TransportErrorCode::invalid_identity);
    }
    return ValidatedDevice{*target, attributes};
  }
  struct stat link_attributes {};
  const bool stable_prefix =
      config.device_path.rfind("/dev/serial/by-id/", 0U) == 0U;
  if (!stable_prefix ||
      !filesystem.lstat(config.device_path, link_attributes) ||
      !S_ISLNK(link_attributes.st_mode) ||
      !filesystem.tty_identity_matches(*target, config.identity)) {
    return error(TransportErrorCode::invalid_identity);
  }
  return ValidatedDevice{*target, attributes};
}

class PosixSerialTransport final : public FrameTransport {
public:
  PosixSerialTransport(const int descriptor, detail::PosixSyscalls &syscalls,
                       detail::TransportClock &clock)
      : descriptor_(descriptor), syscalls_(syscalls), clock_(clock) {}
  ~PosixSerialTransport() override { close(); }

  std::optional<TransportError>
  write_frame(const std::vector<std::uint8_t> &frame,
              const std::chrono::milliseconds timeout) override {
    const auto start = clock_.now();
    if (timeout.count() <= 0) {
      return error(TransportErrorCode::poll_timeout);
    }
    std::size_t offset = 0U;
    while (offset < frame.size()) {
      const auto written = syscalls_.write(descriptor_, frame.data() + offset,
                                           frame.size() - offset);
      if (written > 0) {
        offset += static_cast<std::size_t>(written);
        continue;
      }
      if (written < 0 && errno == EINTR) {
        continue;
      }
      if (written < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        const auto elapsed = clock_.now() - start;
        if (elapsed >= timeout) {
          return error(TransportErrorCode::poll_timeout);
        }
        const auto remaining =
            std::chrono::duration_cast<std::chrono::milliseconds>(timeout -
                                                                  elapsed);
        if (remaining.count() <= 0) {
          return error(TransportErrorCode::poll_timeout);
        }
        pollfd event{descriptor_, POLLOUT, 0};
        const auto maximum_poll_timeout = std::chrono::milliseconds(
            static_cast<std::chrono::milliseconds::rep>(
                std::numeric_limits<int>::max()));
        const int poll_timeout = remaining > maximum_poll_timeout
                                     ? std::numeric_limits<int>::max()
                                     : static_cast<int>(remaining.count());
        const int result = syscalls_.poll(&event, 1, poll_timeout);
        if (result > 0 && (event.revents & POLLOUT) != 0) {
          continue;
        }
        if (result < 0 && errno == EINTR) {
          continue;
        }
        return error(result == 0 ? TransportErrorCode::poll_timeout
                                 : TransportErrorCode::write_failed);
      }
      return error(TransportErrorCode::write_failed);
    }
    return std::nullopt;
  }

  ReadResult read_available() override {
    pollfd event{descriptor_, POLLIN, 0};
    const int poll_result = syscalls_.poll(&event, 1, 0);
    if (poll_result == 0) {
      return std::vector<std::uint8_t>{};
    }
    if (poll_result < 0) {
      if (errno == EINTR) {
        return std::vector<std::uint8_t>{};
      }
      return error(TransportErrorCode::read_failed);
    }
    if ((event.revents & (POLLHUP | POLLERR | POLLNVAL)) != 0) {
      return error(TransportErrorCode::disconnected);
    }
    std::array<std::uint8_t, kReadCapacity> bytes{};
    const auto count = syscalls_.read(descriptor_, bytes.data(), bytes.size());
    if (count > 0) {
      return std::vector<std::uint8_t>(bytes.begin(), bytes.begin() + count);
    }
    if (count < 0 &&
        (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
      return std::vector<std::uint8_t>{};
    }
    return error(count == 0 ? TransportErrorCode::disconnected
                            : TransportErrorCode::read_failed);
  }

  void close() noexcept override {
    if (descriptor_ >= 0) {
      syscalls_.close(descriptor_);
      descriptor_ = -1;
    }
  }
  bool is_open() const noexcept override { return descriptor_ >= 0; }

private:
  int descriptor_;
  detail::PosixSyscalls &syscalls_;
  detail::TransportClock &clock_;
};

TransportOpenResult open_serial(const RuntimeConfig &config,
                                detail::DeviceFilesystem &filesystem) {
  auto validation = validate_device(config, filesystem);
  if (auto *validation_error = std::get_if<TransportError>(&validation)) {
    return *validation_error;
  }
  const auto &validated = std::get<ValidatedDevice>(validation);

  // Open the canonical target, never the mutable symlink string.
  const int descriptor = filesystem.open(
      validated.target, O_RDWR | O_NONBLOCK | O_NOCTTY | O_CLOEXEC);
  if (descriptor < 0) {
    return error(TransportErrorCode::open_failed);
  }
  struct stat opened {};
  if (!filesystem.fstat(descriptor, opened) || !S_ISCHR(opened.st_mode) ||
      opened.st_dev != validated.attributes.st_dev ||
      opened.st_ino != validated.attributes.st_ino ||
      opened.st_rdev != validated.attributes.st_rdev) {
    filesystem.close(descriptor);
    return error(TransportErrorCode::identity_changed);
  }
  // Re-walk the sysfs identity of the opened char device. Scoped to the
  // by-id/identity path: bench /dev/pts peers carry no idVendor/idProduct/
  // serial, so an unconditional walk would fail closed and break the PTY
  // path (mirroring the bench early return in validate_device).
  if (config.mode != BridgeMode::bench_loopback &&
      !filesystem.char_device_identity_matches(opened.st_rdev,
                                               config.identity)) {
    filesystem.close(descriptor);
    return error(TransportErrorCode::identity_changed);
  }
  if (::flock(descriptor, LOCK_EX | LOCK_NB) != 0) {
    const auto lock_error = error(TransportErrorCode::lock_failed);
    filesystem.close(descriptor);
    return lock_error;
  }
  termios attributes{};
  if (::tcgetattr(descriptor, &attributes) != 0) {
    const auto configure_error = error(TransportErrorCode::configure_failed);
    filesystem.close(descriptor);
    return configure_error;
  }
  ::cfmakeraw(&attributes);
  attributes.c_cflag |= CLOCAL | CREAD;
  attributes.c_cflag &= static_cast<tcflag_t>(~(PARENB | CSTOPB | CSIZE));
  attributes.c_cflag |= CS8;
  attributes.c_cc[VMIN] = 0;
  attributes.c_cc[VTIME] = 0;
  const bool speed_failed = ::cfsetispeed(&attributes, B115200) != 0 ||
                            ::cfsetospeed(&attributes, B115200) != 0;
  if (speed_failed || ::tcsetattr(descriptor, TCSANOW, &attributes) != 0) {
    const auto configure_error = error(TransportErrorCode::configure_failed);
    filesystem.close(descriptor);
    return configure_error;
  }
  ::tcflush(descriptor, TCIOFLUSH);
  return std::unique_ptr<FrameTransport>(
      new PosixSerialTransport(descriptor, system_syscalls, system_clock));
}

} // namespace

TransportOpenResult open_posix_serial(const RuntimeConfig &config) {
  return open_serial(config, detail::system_device_filesystem());
}

namespace detail {

std::unique_ptr<FrameTransport>
make_posix_transport_for_test(const int descriptor, PosixSyscalls &syscalls,
                              TransportClock &clock) {
  return std::unique_ptr<FrameTransport>(
      new PosixSerialTransport(descriptor, syscalls, clock));
}

TransportOpenResult open_posix_serial_with(const RuntimeConfig &config,
                                           DeviceFilesystem &filesystem) {
  return open_serial(config, filesystem);
}

} // namespace detail

} // namespace sentry_hardware_bridge
