// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include "sentry_hardware_bridge/shm_region.hpp"

#include <cerrno>
#include <cstring>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace sentry_shm {
namespace {
std::string errno_text(const char *what) {
  return std::string(what) + ": " + std::strerror(errno);
}
} // namespace

ShmMapping::~ShmMapping() {
  if (data_ != nullptr) {
    ::munmap(data_, size_);
  }
  if (owner_) {
    ::shm_unlink(name_.c_str());
  }
}

std::unique_ptr<ShmMapping> ShmMapping::create(const std::string &name,
                                               const std::size_t size,
                                               std::string &error) {
  ::shm_unlink(name.c_str()); // drop a stale object left by a crashed bridge
  const int fd = ::shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0660);
  if (fd < 0) {
    error = errno_text("shm_open(create)");
    return nullptr;
  }
  ::fchmod(fd, 0660); // umask must not narrow the group access
  if (::ftruncate(fd, static_cast<off_t>(size)) != 0) {
    error = errno_text("ftruncate");
    ::close(fd);
    ::shm_unlink(name.c_str());
    return nullptr;
  }
  void *mem = ::mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  ::close(fd);
  if (mem == MAP_FAILED) {
    error = errno_text("mmap");
    ::shm_unlink(name.c_str());
    return nullptr;
  }
  std::memset(mem, 0, size);
  std::unique_ptr<ShmMapping> mapping(new ShmMapping());
  mapping->name_ = name;
  mapping->data_ = mem;
  mapping->size_ = size;
  mapping->owner_ = true;
  return mapping;
}

std::unique_ptr<ShmMapping> ShmMapping::attach(const std::string &name,
                                               const std::size_t size,
                                               const bool writable,
                                               std::string &error) {
  const int fd = ::shm_open(name.c_str(), writable ? O_RDWR : O_RDONLY, 0);
  if (fd < 0) {
    error = errno_text("shm_open(attach)");
    return nullptr;
  }
  struct stat st {};
  if (::fstat(fd, &st) != 0 || static_cast<std::size_t>(st.st_size) != size) {
    error = "shm object size mismatch";
    ::close(fd);
    return nullptr;
  }
  void *mem = ::mmap(nullptr, size,
                     writable ? (PROT_READ | PROT_WRITE) : PROT_READ,
                     MAP_SHARED, fd, 0);
  ::close(fd);
  if (mem == MAP_FAILED) {
    error = errno_text("mmap");
    return nullptr;
  }
  std::unique_ptr<ShmMapping> mapping(new ShmMapping());
  mapping->name_ = name;
  mapping->data_ = mem;
  mapping->size_ = size;
  return mapping;
}

} // namespace sentry_shm
