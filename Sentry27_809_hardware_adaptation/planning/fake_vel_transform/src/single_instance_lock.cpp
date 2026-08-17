// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include "single_instance_lock.hpp"

#include <cerrno>
#include <cstddef>
#include <cstring>
#include <string>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <utility>

namespace fake_vel_transform {
namespace {

std::string production_name() {
  return "fake_vel_transform." + std::to_string(::getuid());
}

} // namespace

SingleInstanceLock::SingleInstanceLock(const int descriptor)
    : descriptor_(descriptor) {}

SingleInstanceLock::~SingleInstanceLock() {
  if (descriptor_ >= 0) {
    ::close(descriptor_);
  }
}

SingleInstanceLock::SingleInstanceLock(SingleInstanceLock &&other) noexcept
    : descriptor_(std::exchange(other.descriptor_, -1)) {}

SingleInstanceLock &
SingleInstanceLock::operator=(SingleInstanceLock &&other) noexcept {
  if (this != &other) {
    if (descriptor_ >= 0) {
      ::close(descriptor_);
    }
    descriptor_ = std::exchange(other.descriptor_, -1);
  }
  return *this;
}

std::variant<SingleInstanceLock, LockError>
SingleInstanceLock::acquire(const std::string &abstract_name) {
  sockaddr_un address{};
  if (abstract_name.empty() ||
      abstract_name.size() > sizeof(address.sun_path) - 1U) {
    return LockError::invalid_name;
  }
  address.sun_family = AF_UNIX;
  address.sun_path[0] = '\0';
  std::memcpy(address.sun_path + 1, abstract_name.data(), abstract_name.size());
  const auto address_length = static_cast<socklen_t>(
      offsetof(sockaddr_un, sun_path) + 1U + abstract_name.size());
  const int descriptor =
      ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
  if (descriptor < 0) {
    return LockError::socket_failed;
  }
  if (::bind(descriptor, reinterpret_cast<const sockaddr *>(&address),
             address_length) != 0) {
    const int bind_error = errno;
    ::close(descriptor);
    return bind_error == EADDRINUSE ? LockError::ownership_unavailable
                                    : LockError::socket_failed;
  }
  return SingleInstanceLock(descriptor);
}

std::variant<SingleInstanceLock, LockError>
SingleInstanceLock::acquire_production() {
  return acquire(production_name());
}

} // namespace fake_vel_transform
