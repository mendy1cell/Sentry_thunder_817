#include "shm_link/shm_map.hpp"

#include <cerrno>
#include <chrono>
#include <cstring>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace shm_link
{
namespace
{
std::string errno_text(const char *what)
{
    return std::string(what) + ": " + std::strerror(errno);
}
}  // namespace

ShmMap::~ShmMap()
{
    if (data_ != nullptr)
        ::munmap(data_, size_);
    if (owner_)
        ::shm_unlink(name_.c_str());
}

std::unique_ptr<ShmMap> ShmMap::attach(const std::string &name, std::size_t size,
                                       bool writable, std::string &error)
{
    const int fd = ::shm_open(name.c_str(), writable ? O_RDWR : O_RDONLY, 0);
    if (fd < 0)
    {
        error = errno_text("shm_open(attach)");
        return nullptr;
    }
    struct stat st{};
    if (::fstat(fd, &st) != 0 || static_cast<std::size_t>(st.st_size) != size)
    {
        error = "shm object size mismatch";
        ::close(fd);
        return nullptr;
    }
    void *mem = ::mmap(nullptr, size, writable ? (PROT_READ | PROT_WRITE) : PROT_READ,
                       MAP_SHARED, fd, 0);
    ::close(fd);
    if (mem == MAP_FAILED)
    {
        error = errno_text("mmap");
        return nullptr;
    }
    std::unique_ptr<ShmMap> map(new ShmMap());
    map->name_ = name;
    map->data_ = mem;
    map->size_ = size;
    map->dev_ = st.st_dev;
    map->ino_ = st.st_ino;
    return map;
}

std::unique_ptr<ShmMap> ShmMap::create(const std::string &name, std::size_t size,
                                       std::string &error)
{
    ::shm_unlink(name.c_str());
    const int fd = ::shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0660);
    if (fd < 0)
    {
        error = errno_text("shm_open(create)");
        return nullptr;
    }
    ::fchmod(fd, 0660);
    if (::ftruncate(fd, static_cast<off_t>(size)) != 0)
    {
        error = errno_text("ftruncate");
        ::close(fd);
        ::shm_unlink(name.c_str());
        return nullptr;
    }
    struct stat st{};
    ::fstat(fd, &st);
    void *mem = ::mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (mem == MAP_FAILED)
    {
        error = errno_text("mmap");
        ::shm_unlink(name.c_str());
        return nullptr;
    }
    std::memset(mem, 0, size);
    std::unique_ptr<ShmMap> map(new ShmMap());
    map->name_ = name;
    map->data_ = mem;
    map->size_ = size;
    map->owner_ = true;
    map->dev_ = st.st_dev;
    map->ino_ = st.st_ino;
    return map;
}

bool ShmMap::still_current() const
{
    const int fd = ::shm_open(name_.c_str(), O_RDONLY, 0);
    if (fd < 0)
        return false;
    struct stat st{};
    const bool ok = ::fstat(fd, &st) == 0 && st.st_dev == dev_ && st.st_ino == ino_;
    ::close(fd);
    return ok;
}

std::uint64_t make_epoch()
{
    const auto ns = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
    std::uint64_t epoch = ns ^ (static_cast<std::uint64_t>(::getpid()) << 40U) ^
                          sentry_shm::now_real_ns();
    return epoch == 0 ? 1 : epoch;
}

}  // namespace shm_link
