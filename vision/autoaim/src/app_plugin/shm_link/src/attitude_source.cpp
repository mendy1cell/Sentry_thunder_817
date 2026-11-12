#include "shm_link/attitude_source.hpp"

#include <glog/logging.h>

namespace shm_link
{
using namespace sentry_shm;

AttitudeSource::AttitudeSource(const ShmLinkConfig &config) : config_(config)
{
    interp_.time_offset_s = config.attitude_time_offset_s;
    interp_.max_extrapolation_s = config.max_extrapolation_s;
}

bool AttitudeSource::ensure_attached()
{
    const auto now = std::chrono::steady_clock::now();
    if (map_ && now - last_current_check_ >= std::chrono::milliseconds(500))
    {
        last_current_check_ = now;
        if (!map_->still_current())
        {
            LOG(INFO) << "[AttitudeSource] " << config_.b2v_name << " was recreated, re-attaching";
            map_.reset();
            last_attach_try_ = {};
        }
    }
    if (map_)
        return true;
    if (last_attach_try_ != std::chrono::steady_clock::time_point{} &&
        now - last_attach_try_ < std::chrono::duration<double>(config_.attach_retry_s))
        return false;
    last_attach_try_ = now;
    std::string error;
    map_ = attach_region<B2vRegion>(config_.b2v_name, kMagicB2v, false, error);
    if (!map_)
    {
        LOG(WARNING) << "[AttitudeSource] attach " << config_.b2v_name << " failed: " << error;
        return false;
    }
    last_current_check_ = now;
    LOG(INFO) << "[AttitudeSource] attached " << config_.b2v_name;
    return true;
}

AttitudeSource::Lookup AttitudeSource::lookup(std::uint64_t image_real_ns)
{
    Lookup out;
    if (!ensure_attached())
    {
        ++stats_.dead;
        return out;
    }
    const auto &region = *static_cast<const B2vRegion *>(map_->data());
    out.region_alive = header_alive(region.header, now_mono_ns(), kHeartbeatTimeoutNs);
    if (!out.region_alive)
    {
        ++stats_.dead;
        return out;
    }
    collect_vision_points(region.ring, points_);
    out.interp = interpolate_attitude(points_, image_real_ns, interp_);
    switch (out.interp.status)
    {
        case InterpStatus::Ok: ++stats_.ok; break;
        case InterpStatus::Extrapolated: ++stats_.extrapolated; break;
        case InterpStatus::TooNew: ++stats_.too_new; break;
        case InterpStatus::TooOld: ++stats_.too_old; break;
        case InterpStatus::Empty: ++stats_.empty; break;
    }
    return out;
}

double AttitudeSource::newest_minus_image_ms(std::uint64_t image_real_ns) const
{
    if (points_.empty())
        return 0.0;
    return (static_cast<double>(points_.back().t_real_ns) - static_cast<double>(image_real_ns)) * 1e-6;
}

}  // namespace shm_link
