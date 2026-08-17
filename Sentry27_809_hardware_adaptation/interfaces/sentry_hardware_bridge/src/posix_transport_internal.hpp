// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef SENTRY_HARDWARE_BRIDGE__POSIX_TRANSPORT_INTERNAL_HPP_
#define SENTRY_HARDWARE_BRIDGE__POSIX_TRANSPORT_INTERNAL_HPP_

#include <chrono>
#include <cstddef>
#include <memory>
#include <optional>
#include <poll.h>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>

#include "sentry_hardware_bridge/transport.hpp"

namespace sentry_hardware_bridge::detail {

class PosixSyscalls {
public:
  virtual ~PosixSyscalls() = default;
  virtual ssize_t write(int descriptor, const void *data, std::size_t size) = 0;
  virtual int poll(struct pollfd *events, nfds_t count, int timeout) = 0;
  virtual ssize_t read(int descriptor, void *data, std::size_t size) = 0;
  virtual int close(int descriptor) = 0;
};

// Path-resolution surface of the serial open; injectable to simulate the
// validate/open TOCTOU race in tests.
class DeviceFilesystem {
public:
  virtual ~DeviceFilesystem() = default;
  virtual std::optional<std::string> canonical(const std::string &path) = 0;
  virtual bool stat(const std::string &path, struct stat &attributes) = 0;
  virtual bool lstat(const std::string &path, struct stat &attributes) = 0;
  // Walks /sys/class/tty/<tty>/device upward for idVendor/idProduct/serial.
  virtual bool tty_identity_matches(const std::string &canonical_target,
                                    const DeviceIdentity &identity) = 0;
  // Walks /sys/dev/char/<major>:<minor> upward for the same attributes.
  virtual bool char_device_identity_matches(dev_t device,
                                            const DeviceIdentity &identity) = 0;
  virtual int open(const std::string &path, int flags) = 0;
  virtual bool fstat(int descriptor, struct stat &attributes) = 0;
  virtual void close(int descriptor) = 0;
};

class TransportClock {
public:
  using TimePoint = std::chrono::steady_clock::time_point;
  virtual ~TransportClock() = default;
  virtual TimePoint now() const = 0;
};

std::unique_ptr<FrameTransport>
make_posix_transport_for_test(int descriptor, PosixSyscalls &syscalls,
                              TransportClock &clock);

TransportOpenResult open_posix_serial_with(const RuntimeConfig &config,
                                           DeviceFilesystem &filesystem);

DeviceFilesystem &system_device_filesystem();

} // namespace sentry_hardware_bridge::detail

#endif
