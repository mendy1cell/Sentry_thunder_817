#pragma once

// ShmSendEncoder: counterpart of SendEncoderPlugin for the Sentry hardware_bridge
// link. No serial I/O: FireResult -> 0xA5/0xA6 command + selected target are
// written into the bridge's /sentry_v2b shared memory; the bridge encodes and
// sends the frames. The chassis frames (0xA4/0xA3) are NOT declared, read or
// written: the navigation stack owns the chassis through the bridge.
//
// The v2b heartbeat is refreshed by a dedicated thread (5 ms) so it does not
// depend on the planner group's wake-up rate; command freshness is carried by
// V2bCommand::stamp_mono_ns.

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

#include "SendEncoder.hpp"
#include "context.hpp"
#include "plugin_topics.hpp"
#include "shm_link/send_core.hpp"
#include "shm_link/shm_config.hpp"
#include "shm_link/shm_map.hpp"
#include "type/ECSData.hpp"
#include "type/FireResult.hpp"

namespace app_plugin
{

class ShmSendEncoder final : public ::SendEncoder
{
public:
    ~ShmSendEncoder() override;
    void declare(app::Context &context) override;
    void process(const app::Context &context) override;

private:
    void ensure_attached();
    void heartbeat_loop();

    shm_link::ShmLinkConfig config_{};
    std::unique_ptr<::LatestBuffer<FireResult>::Subscriber> fire_input_;
    std::optional<LatestChannel<ECSData>::Subscriber> ecs_sub_;
    std::optional<ECSData> last_ecs_;

    std::mutex region_mutex_;  // guards map_/core_ against the heartbeat thread
    std::unique_ptr<shm_link::ShmMap> map_;
    std::optional<shm_link::SendCore> core_;
    std::thread heartbeat_thread_;
    std::atomic<bool> stop_{false};

    std::chrono::steady_clock::time_point last_attach_try_{};
    std::chrono::steady_clock::time_point last_current_check_{};
    std::chrono::steady_clock::time_point last_stats_log_{};
    std::uint64_t commands_ = 0;
    std::uint64_t skipped_ = 0;
};

}  // namespace app_plugin
