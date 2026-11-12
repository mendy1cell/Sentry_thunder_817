#pragma once

// Attitude interpolation at an image timestamp (pure functions, unit-tested).
//
// Samples come from the bridge's attitude ring, keyed by rx_real_ns
// (system_clock, the same clock as the camera's InputFrame::timestamp).
// Only 0x5A-sourced samples are used: 0x5E-sourced samples repeat the previous
// 0x5A yaw/pitch/roll at a later time and would bias the interpolation.

#include <cstddef>
#include <cstdint>
#include <vector>

#include <sentry_hardware_bridge/shm_protocol.hpp>

namespace shm_link
{

struct AttitudePoint
{
    std::uint64_t t_real_ns = 0;
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
};

struct InterpConfig
{
    // lookup time = image time + time_offset_s
    double time_offset_s = 0.0;
    // allowed distance past the newest sample (linear extrapolation)
    double max_extrapolation_s = 0.010;
};

enum class InterpStatus : std::uint8_t
{
    Ok,            // bracketed by two samples
    Extrapolated,  // newer than the newest sample, within max_extrapolation_s
    TooNew,        // newer than newest + max_extrapolation_s  -> stale
    TooOld,        // older than the oldest sample              -> stale
    Empty,         // no usable samples                         -> stale
};

struct InterpResult
{
    InterpStatus status = InterpStatus::Empty;
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    std::int64_t lookup_ns = 0;  // image time + offset actually used
    bool usable() const noexcept
    {
        return status == InterpStatus::Ok || status == InterpStatus::Extrapolated;
    }
};

// Wrap an angle into (-pi, pi].
double wrap_pi(double angle);

// points must be sorted by t_real_ns ascending.
InterpResult interpolate_attitude(const std::vector<AttitudePoint> &points,
                                  std::uint64_t image_real_ns, const InterpConfig &config);

// Collect the 0x5A-sourced samples still held by the ring (ascending, only
// non-decreasing timestamps) into `out`. Returns the sample count.
std::size_t collect_vision_points(const sentry_shm::AttitudeRing &ring,
                                  std::vector<AttitudePoint> &out);

}  // namespace shm_link
