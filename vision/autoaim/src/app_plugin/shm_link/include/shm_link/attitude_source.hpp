#pragma once

// Ring-backed attitude lookup for TrackerManager: attaches (read-only) to the
// bridge's b2v region, retries every attach_retry_s, re-attaches after a bridge
// restart, and answers "attitude at this image time".

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "shm_link/attitude_interp.hpp"
#include "shm_link/shm_config.hpp"
#include "shm_link/shm_map.hpp"

namespace shm_link
{

class AttitudeSource
{
public:
    explicit AttitudeSource(const ShmLinkConfig &config);

    struct Lookup
    {
        bool region_alive = false;  // attached and bridge heartbeat < 50 ms old
        InterpResult interp;
    };
    Lookup lookup(std::uint64_t image_real_ns);

    struct Stats
    {
        std::uint64_t ok = 0, extrapolated = 0, too_new = 0, too_old = 0, empty = 0, dead = 0;
    };
    const Stats &stats() const noexcept { return stats_; }
    // newest 0x5A sample age relative to `image_real_ns` (ms), for logs
    double newest_minus_image_ms(std::uint64_t image_real_ns) const;

private:
    bool ensure_attached();

    ShmLinkConfig config_;
    InterpConfig interp_;
    std::unique_ptr<ShmMap> map_;
    std::chrono::steady_clock::time_point last_attach_try_{};
    std::chrono::steady_clock::time_point last_current_check_{};
    std::vector<AttitudePoint> points_;
    Stats stats_;
};

}  // namespace shm_link
