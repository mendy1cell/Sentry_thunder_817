#pragma once

// Small POSIX shm mapper for the AutoAim side of the sentry_shm link.
// Attach-only in production (the bridge creates both regions); create() exists
// so tests and tools can stand in for the bridge.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include <sys/types.h>

#include <sentry_hardware_bridge/shm_protocol.hpp>

namespace shm_link
{

class ShmMap
{
public:
    ~ShmMap();
    ShmMap(const ShmMap &) = delete;
    ShmMap &operator=(const ShmMap &) = delete;

    // Attach to an existing object; its size must equal `size`.
    static std::unique_ptr<ShmMap> attach(const std::string &name, std::size_t size,
                                          bool writable, std::string &error);
    // Test/tool helper: create (unlinking any stale object), zero-filled, 0660;
    // unlinks the name again on destruction.
    static std::unique_ptr<ShmMap> create(const std::string &name, std::size_t size,
                                          std::string &error);

    void *data() const noexcept { return data_; }
    const std::string &name() const noexcept { return name_; }

    // True while `name` still refers to the object that was mapped (false once
    // the creator unlinked/recreated it, e.g. after a bridge restart).
    bool still_current() const;

private:
    ShmMap() = default;
    std::string name_;
    void *data_{nullptr};
    std::size_t size_{0};
    bool owner_{false};
    dev_t dev_{0};
    ino_t ino_{0};
};

// Attach + validate header (magic / version / size) for region type T.
template <class T>
std::unique_ptr<ShmMap> attach_region(const std::string &name, std::uint32_t magic,
                                      bool writable, std::string &error)
{
    auto map = ShmMap::attach(name, sizeof(T), writable, error);
    if (!map)
        return nullptr;
    const auto &header = static_cast<const T *>(map->data())->header;
    const auto check = sentry_shm::header_check(header, magic,
                                                static_cast<std::uint32_t>(sizeof(T)));
    if (check != sentry_shm::HeaderCheck::ok)
    {
        error = "shm header rejected (magic/version/size mismatch)";
        return nullptr;
    }
    return map;
}

template <class T>
T *region_of(const std::unique_ptr<ShmMap> &map)
{
    return map ? static_cast<T *>(map->data()) : nullptr;
}

// Fresh non-zero epoch for a writer session.
std::uint64_t make_epoch();

}  // namespace shm_link
