#include "shm_link/attitude_interp.hpp"

#include <algorithm>
#include <cmath>

namespace shm_link
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
}

double wrap_pi(double angle)
{
    if (!std::isfinite(angle))
        return angle;
    double wrapped = std::fmod(angle + kPi, 2.0 * kPi);
    if (wrapped <= 0.0)
        wrapped += 2.0 * kPi;
    return wrapped - kPi;
}

InterpResult interpolate_attitude(const std::vector<AttitudePoint> &points,
                                  std::uint64_t image_real_ns, const InterpConfig &config)
{
    InterpResult result;
    if (points.empty())
        return result;

    const auto lookup = static_cast<std::int64_t>(image_real_ns) +
                        static_cast<std::int64_t>(std::llround(config.time_offset_s * 1e9));
    result.lookup_ns = lookup;
    const auto at = [](const AttitudePoint &p) { return static_cast<std::int64_t>(p.t_real_ns); };
    const auto max_extrap = static_cast<std::int64_t>(std::llround(config.max_extrapolation_s * 1e9));

    const AttitudePoint &oldest = points.front();
    const AttitudePoint &newest = points.back();
    if (lookup < at(oldest))
    {
        result.status = InterpStatus::TooOld;
        return result;
    }
    if (lookup - at(newest) > max_extrap)
    {
        result.status = InterpStatus::TooNew;
        return result;
    }

    const auto lerp = [&](const AttitudePoint &a, const AttitudePoint &b, double t) {
        result.roll = a.roll + (b.roll - a.roll) * t;
        result.pitch = a.pitch + (b.pitch - a.pitch) * t;
        result.yaw = wrap_pi(a.yaw + wrap_pi(b.yaw - a.yaw) * t);
    };

    if (lookup >= at(newest))
    {
        // at or beyond the newest sample (within max_extrap)
        if (points.size() < 2 || lookup == at(newest))
        {
            result.roll = newest.roll;
            result.pitch = newest.pitch;
            result.yaw = newest.yaw;
            result.status = lookup == at(newest) ? InterpStatus::Ok : InterpStatus::Extrapolated;
            return result;
        }
        const AttitudePoint &prev = points[points.size() - 2];
        const double span = static_cast<double>(at(newest) - at(prev));
        if (span <= 0.0)
        {
            result.roll = newest.roll;
            result.pitch = newest.pitch;
            result.yaw = newest.yaw;
        }
        else
        {
            lerp(prev, newest, static_cast<double>(lookup - at(prev)) / span);
        }
        result.status = InterpStatus::Extrapolated;
        return result;
    }

    // oldest <= lookup < newest: find first point with t > lookup
    const auto upper = std::upper_bound(
        points.begin(), points.end(), lookup,
        [&](std::int64_t value, const AttitudePoint &p) { return value < at(p); });
    const AttitudePoint &b = *upper;
    const AttitudePoint &a = *(upper - 1);
    const double span = static_cast<double>(at(b) - at(a));
    lerp(a, b, span > 0.0 ? static_cast<double>(lookup - at(a)) / span : 0.0);
    result.status = InterpStatus::Ok;
    return result;
}

std::size_t collect_vision_points(const sentry_shm::AttitudeRing &ring,
                                  std::vector<AttitudePoint> &out)
{
    using namespace sentry_shm;
    out.clear();
    const std::uint64_t count = ring_count(ring);
    if (count == 0)
        return 0;
    const std::uint64_t first = count > kAttitudeRingSize ? count - kAttitudeRingSize + 1 : 1;
    for (std::uint64_t index = first; index <= count; ++index)
    {
        AttitudeSample s;
        if (!ring_read(ring, index, s))
            continue;
        if (s.source != 0x5AU || (s.flags & kAttFlagHaveVision) == 0U)
            continue;
        if (!out.empty() && s.rx_real_ns < out.back().t_real_ns)
            continue;  // keep timestamps non-decreasing
        out.push_back({s.rx_real_ns, s.roll, s.pitch, s.yaw});
    }
    return out.size();
}

}  // namespace shm_link
