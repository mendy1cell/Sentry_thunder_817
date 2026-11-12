#pragma once

// config/plugins/ShmLink.json — shared by ShmReceiveDecoder, ShmSendEncoder and
// TrackerManager (attitude interpolation). Missing file/keys -> defaults.

#include <filesystem>
#include <string>

#include <sentry_hardware_bridge/shm_protocol.hpp>

namespace shm_link
{

struct ShmLinkConfig
{
    std::string b2v_name = sentry_shm::kDefaultB2vName;
    std::string v2b_name = sentry_shm::kDefaultV2bName;
    // Added to the image timestamp before looking the attitude up
    // (sample_time = image_time + offset). Positive = attitude is read later
    // than the image time. Tune on the robot.
    double attitude_time_offset_s = 0.0;
    // How far past the newest sample the lookup may extrapolate.
    double max_extrapolation_s = 0.010;
    // Re-attach attempt period while the region is missing/invalid.
    double attach_retry_s = 1.0;
    // Heartbeat refresh period of ShmSendEncoder's own thread.
    double heartbeat_period_s = 0.005;
};

// Throws std::runtime_error on malformed values. `json_text` empty -> defaults.
ShmLinkConfig parse_shm_link_config(const std::string &json_text);
// File missing -> defaults (fail-open); present but invalid -> throws.
ShmLinkConfig load_shm_link_config(const std::filesystem::path &path);
std::filesystem::path default_shm_link_config_path();

// Process-wide marker set by ShmReceiveDecoder::declare() so other plugins
// (TrackerManager) know the shm decoder is the attitude source.
inline constexpr const char *kShmDecoderEnv = "AUTOAIM_SHM_DECODER";
void mark_shm_decoder_active();
bool shm_decoder_active();

}  // namespace shm_link
