#include "sim_hub.hpp"

#include <glog/logging.h>

#include "common/paths.hpp"

namespace sim_plugin
{

SimHub &SimHub::instance()
{
    static SimHub hub;
    return hub;
}

const SimConfig &SimHub::configure()
{
    std::lock_guard<std::mutex> guard(mutex_);
    if (!configured_)
    {
        config_ = loadSimConfig(common::pluginConfigPath("SimLink.json"));
        configured_ = true;
        LOG(INFO) << "[SimLink] config ok: channel=" << config_.channel
                  << " command_rate_hz=" << config_.command_rate_hz
                  << " use_sim_weapon=" << (config_.use_sim_weapon ? 1 : 0)
                  << " mcu{k=" << config_.mcu.solver.k << " s_static=" << config_.mcu.solver.s_static
                  << " z_static=" << config_.mcu.solver.z_static
                  << " bias_ms=" << config_.mcu.solver.bias_time_ms
                  << " yaw_off=" << config_.mcu.solver.yaw_offset
                  << " pitch_off=" << config_.mcu.solver.pitch_offset << "}"
                  << " camera_roi=(" << config_.camera_roi.offset_x << "," << config_.camera_roi.offset_y << " "
                  << config_.camera_roi.width << "x" << config_.camera_roi.height << ")";
    }
    return config_;
}

std::shared_ptr<link::SimClient> SimHub::client()
{
    std::lock_guard<std::mutex> guard(mutex_);
    if (client_)
        return client_;
    if (!configured_)
        return nullptr;

    const auto now = std::chrono::steady_clock::now();
    if (now - last_connect_attempt_ < std::chrono::seconds(1))
        return nullptr;
    last_connect_attempt_ = now;

    try
    {
        client_ = std::make_shared<link::SimClient>(config_.channel);
        LOG(INFO) << "[SimLink] connected to simulator channel '" << config_.channel << "'";
    }
    catch (const std::exception &e)
    {
        if (now - last_warn_ >= std::chrono::seconds(1))
        {
            last_warn_ = now;
            LOG(WARNING) << "[SimLink] simulator not available (retrying at 1Hz): " << e.what();
        }
    }
    return client_;
}

void SimHub::drop(const char *reason)
{
    std::lock_guard<std::mutex> guard(mutex_);
    if (client_)
        LOG(WARNING) << "[SimLink] dropping simulator connection: " << reason;
    client_.reset();
    last_connect_attempt_ = {};
}

timetool::Timestamp SimHub::toTimestamp(const link::Sample &sample)
{
    std::lock_guard<std::mutex> guard(mutex_);
    const auto sim_offset = std::chrono::duration_cast<timetool::Timestamp::duration>(
        std::chrono::duration<double>(sample.sim_time));
    if (anchor_generation_ != sample.generation || anchor_.time_since_epoch().count() == 0)
    {
        anchor_generation_ = sample.generation;
        anchor_ = timetool::now() - sim_offset;
    }
    return anchor_ + sim_offset;
}

} // namespace sim_plugin
