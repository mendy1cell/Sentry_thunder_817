// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef SENTRY_HARDWARE_BRIDGE__SHM_REGION_HPP_
#define SENTRY_HARDWARE_BRIDGE__SHM_REGION_HPP_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "sentry_hardware_bridge/shm_protocol.hpp"

namespace sentry_shm {

// Thin POSIX shm_open/ftruncate/mmap wrapper (ROS-free). Owns the mapping.
class ShmMapping {
public:
  ~ShmMapping();
  ShmMapping(const ShmMapping &) = delete;
  ShmMapping &operator=(const ShmMapping &) = delete;

  // Creator: unlink any stale object, create O_EXCL with mode 0660, size it,
  // map read-write, zero-fill. Unlinks the name again on destruction.
  static std::unique_ptr<ShmMapping> create(const std::string &name,
                                            std::size_t size,
                                            std::string &error);
  // Attach to an existing object. size must match the object exactly.
  static std::unique_ptr<ShmMapping> attach(const std::string &name,
                                            std::size_t size, bool writable,
                                            std::string &error);
  void *data() const noexcept { return data_; }
  const std::string &name() const noexcept { return name_; }

private:
  ShmMapping() = default;
  std::string name_;
  void *data_{nullptr};
  std::size_t size_{0U};
  bool owner_{false};
};

// Writer end of a region of type T (T has a ShmHeader as its first member).
template <class T> class ShmWriter {
public:
  // magic: kMagicB2v / kMagicV2b. Bridge-side creation: initialises header.
  static std::unique_ptr<ShmWriter> create(const std::string &name,
                                           const std::uint32_t magic,
                                           std::string &error) {
    auto map = ShmMapping::create(name, sizeof(T), error);
    if (!map) {
      return nullptr;
    }
    header_init(static_cast<T *>(map->data())->header, magic,
                static_cast<std::uint32_t>(sizeof(T)));
    return std::unique_ptr<ShmWriter>(new ShmWriter(std::move(map)));
  }
  // Writer-process attach (vision side / tests): validates the header.
  static std::unique_ptr<ShmWriter>
  attach(const std::string &name, const std::uint32_t magic,
         std::string &error) {
    auto map = ShmMapping::attach(name, sizeof(T), true, error);
    if (!map) {
      return nullptr;
    }
    const auto check =
        header_check(static_cast<T *>(map->data())->header, magic,
                     static_cast<std::uint32_t>(sizeof(T)));
    if (check != HeaderCheck::ok) {
      error = "shm header rejected (magic/version/size mismatch)";
      return nullptr;
    }
    return std::unique_ptr<ShmWriter>(new ShmWriter(std::move(map)));
  }
  T &get() noexcept { return *static_cast<T *>(map_->data()); }
  const T &get() const noexcept { return *static_cast<const T *>(map_->data()); }

private:
  explicit ShmWriter(std::unique_ptr<ShmMapping> map) : map_(std::move(map)) {}
  std::unique_ptr<ShmMapping> map_;
};

// Read-only attach; rejects magic / version / size mismatch.
template <class T> class ShmReader {
public:
  static std::unique_ptr<ShmReader>
  attach(const std::string &name, const std::uint32_t magic,
         std::string &error) {
    auto map = ShmMapping::attach(name, sizeof(T), false, error);
    if (!map) {
      return nullptr;
    }
    const auto check =
        header_check(static_cast<const T *>(map->data())->header, magic,
                     static_cast<std::uint32_t>(sizeof(T)));
    if (check != HeaderCheck::ok) {
      error = "shm header rejected (magic/version/size mismatch)";
      return nullptr;
    }
    return std::unique_ptr<ShmReader>(new ShmReader(std::move(map)));
  }
  const T &get() const noexcept { return *static_cast<const T *>(map_->data()); }

private:
  explicit ShmReader(std::unique_ptr<ShmMapping> map) : map_(std::move(map)) {}
  std::unique_ptr<ShmMapping> map_;
};

} // namespace sentry_shm

#endif
