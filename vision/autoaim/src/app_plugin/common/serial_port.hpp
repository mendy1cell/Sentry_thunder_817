#pragma once

// Shared serial port utility for the migrated rm-vision plugins (G5:
// single termios authority). ReceiveDecoder opens with Direction::Read
// (O_RDONLY), SendEncoder with Direction::Write (O_WRONLY) — both share this
// one implementation so the two plugins can never disagree on termios
// settings, reconnect rhythm, or USB re-enumeration behavior.
//
// Reconnect semantics are aligned with rm_vision_ws rm_serial_driver.cpp
// reopenPort(): periodic (~1 Hz) close-then-open attempts against the
// configured device path; a USB re-enumeration is recovered by simply
// re-opening the same path once the node reappears.
//
// This file intentionally has NO dependency on the framework core or glog so
// it can be compiled/link-line'd by any consumer; callers own rate-limited
// logging per the plugin error contract (G8).

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>

namespace app_plugin
{

class SerialPort
{
public:
    enum class Direction
    {
        Read,  // O_RDONLY — ReceiveDecoder
        Write, // O_WRONLY — SendEncoder
    };

    static constexpr std::chrono::milliseconds kDefaultReconnectInterval{1000};

    // Does NOT open the device; call open() or let update() do it lazily.
    explicit SerialPort(std::string device_path, Direction direction,
                        std::chrono::milliseconds reconnect_interval = kDefaultReconnectInterval);
    ~SerialPort();

    SerialPort(const SerialPort &) = delete;
    SerialPort &operator=(const SerialPort &) = delete;

    // Open the device and apply the 115200 8N1 no-flow-control termios config
    // exactly once. Returns false (and keeps last_error() fresh) on failure —
    // never throws.
    bool open();

    // Idempotent close; forgets the fd but keeps the device path for reopen.
    void close() noexcept;

    bool is_open() const noexcept;

    // Non-blocking read: number of bytes placed into dst (0 when nothing is
    // available), -1 on hard error / when closed (treat as "device lost" and
    // drive recovery via update()).
    int read(std::uint8_t *dst, std::size_t max_bytes);

    // Non-blocking write: loops while the kernel keeps accepting bytes, so a
    // single call writes as much as possible; returns the number of bytes
    // written (possibly < len on EAGAIN — callers MUST retry the remainder,
    // no bytes may be dropped), or -1 on hard error / when closed.
    int write(const std::uint8_t *src, std::size_t len);

    // Rate-limited reconnect state machine (reopenPort rhythm). Call once per
    // process() round; a no-op while the port is healthy. Re-attempts
    // open() at most once per reconnect_interval against the configured path,
    // which also covers USB re-enumeration once the device node reappears.
    // Returns true when the port is open afterwards.
    bool update();

    // Poll/select integration: -1 when closed.
    int fd() const noexcept { return fd_; }

    const std::string &device_path() const noexcept { return device_path_; }
    const std::string &last_error() const noexcept { return last_error_; }

private:
    bool apply_termios_once();

    std::string device_path_;
    Direction direction_;
    std::chrono::milliseconds reconnect_interval_;
    int fd_{-1};
    std::string last_error_{"port not open"};
    std::chrono::steady_clock::time_point last_reconnect_attempt_{};
};

} // namespace app_plugin
