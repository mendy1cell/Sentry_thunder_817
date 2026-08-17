// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef FAKE_VEL_TRANSFORM__SRC__SINGLE_INSTANCE_LOCK_HPP_
#define FAKE_VEL_TRANSFORM__SRC__SINGLE_INSTANCE_LOCK_HPP_

#include <cstdint>
#include <string>
#include <variant>

namespace fake_vel_transform {

enum class LockError : std::uint8_t {
  invalid_name,
  socket_failed,
  ownership_unavailable
};

class SingleInstanceLock {
public:
  ~SingleInstanceLock();
  SingleInstanceLock(const SingleInstanceLock &) = delete;
  SingleInstanceLock &operator=(const SingleInstanceLock &) = delete;
  SingleInstanceLock(SingleInstanceLock &&other) noexcept;
  SingleInstanceLock &operator=(SingleInstanceLock &&other) noexcept;

  static std::variant<SingleInstanceLock, LockError> acquire_production();

private:
  explicit SingleInstanceLock(int descriptor);
  static std::variant<SingleInstanceLock, LockError>
  acquire(const std::string &abstract_name);

  int descriptor_{-1};
};

} // namespace fake_vel_transform

#endif
