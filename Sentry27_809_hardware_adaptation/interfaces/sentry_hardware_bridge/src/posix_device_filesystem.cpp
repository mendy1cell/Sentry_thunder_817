// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include "posix_transport_internal.hpp"

#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <unistd.h>

namespace sentry_hardware_bridge {
namespace {

std::optional<std::string> read_text(const std::filesystem::path &path) {
  std::ifstream input(path);
  std::string value;
  if (!(input >> value)) {
    return std::nullopt;
  }
  return value;
}

bool identity_walk(const std::filesystem::path &start,
                   const DeviceIdentity &identity) {
  std::error_code filesystem_error;
  auto device = std::filesystem::canonical(start, filesystem_error);
  while (!filesystem_error && device != device.root_path()) {
    const auto vid = read_text(device / "idVendor");
    const auto pid = read_text(device / "idProduct");
    const auto serial = read_text(device / "serial");
    if (vid && pid && serial) {
      return *vid == identity.vid && *pid == identity.pid &&
             *serial == identity.serial_number;
    }
    device = device.parent_path();
  }
  return false;
}

bool matches_identity(const std::filesystem::path &target,
                      const DeviceIdentity &identity) {
  return identity_walk(std::filesystem::path("/sys/class/tty") /
                           target.filename() / "device",
                       identity);
}

bool char_device_matches_identity(const dev_t device,
                                  const DeviceIdentity &identity) {
  const auto entry = std::to_string(major(device)) + ":" +
                     std::to_string(minor(device));
  return identity_walk(std::filesystem::path("/sys/dev/char") / entry,
                       identity);
}

class SystemDeviceFilesystem final : public detail::DeviceFilesystem {
public:
  std::optional<std::string> canonical(const std::string &path) override {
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
    return ::lstat(path.c_str(), &attributes) == 0;
  }
  bool tty_identity_matches(const std::string &target,
                            const DeviceIdentity &identity) override {
    return matches_identity(std::filesystem::path(target), identity);
  }
  bool char_device_identity_matches(const dev_t device,
                                    const DeviceIdentity &identity) override {
    return char_device_matches_identity(device, identity);
  }
  int open(const std::string &path, const int flags) override {
    return ::open(path.c_str(), flags);
  }
  bool fstat(const int descriptor, struct stat &attributes) override {
    return ::fstat(descriptor, &attributes) == 0;
  }
  void close(const int descriptor) override { ::close(descriptor); }
};

SystemDeviceFilesystem singleton;

} // namespace

namespace detail {

DeviceFilesystem &system_device_filesystem() { return singleton; }

} // namespace detail

} // namespace sentry_hardware_bridge
