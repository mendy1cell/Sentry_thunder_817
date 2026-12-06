#pragma once

// ShmReceiveDecoder: replaces the serial RmReceiveDecoder when the Sentry
// hardware_bridge owns the serial port. Reads the bridge's /sentry_b2v shared
// memory (attitude ring + referee snapshot) and publishes the same four
// LatestChannels (ecs/control/referee/gimbal_state), so downstream plugins are
// unchanged. Mutually exclusive with ReceiveDecoder/MockReceiveDecoder (one
// LatestChannel producer only).
//
// Stale handling: bridge heartbeat > 50 ms old or a changed writer epoch ->
// no more publishing and one ControlSignal{reset_tracker=true}.

#include <chrono>
#include <memory>
#include <optional>

#include <glog/logging.h>

#include "ReceiveDecoder.hpp"
#include "plugin_topics.hpp"
#include "receive_decoder/referee_foxglove_viz.hpp"
#include "shm_link/receive_core.hpp"
#include "shm_link/shm_config.hpp"
#include "shm_link/shm_map.hpp"
#include "type/ControlSignal.hpp"
#include "type/ECSData.hpp"
#include "type/GimbalState.hpp"
#include "type/RefereeData.hpp"

namespace app_plugin
{

class ShmReceiveDecoder final : public ReceiveDecoder
{
public:
    void declare(app::Context &context) override;
    void process(const app::Context &context) override;

private:
    void ensure_attached();

    shm_link::ShmLinkConfig config_{};
    std::optional<LatestChannel<ECSData>::Publisher> ecs_pub_;
    std::optional<LatestChannel<ControlSignal>::Publisher> control_pub_;
    std::optional<LatestChannel<RefereeData>::Publisher> referee_pub_;
    std::optional<LatestChannel<GimbalState>::Publisher> gimbal_pub_;

    std::unique_ptr<shm_link::ShmMap> map_;
    shm_link::ReceiveCore core_;
    shm_link::ReceiveEvents events_;
    shm_link::ReceiveCore::State last_state_ = shm_link::ReceiveCore::State::NoRegion;

    std::chrono::steady_clock::time_point last_attach_try_{};
    std::chrono::steady_clock::time_point last_current_check_{};
    std::chrono::steady_clock::time_point last_summary_log_{};

    receive_decoder::RefereeFoxgloveViz referee_viz_;
};

}  // namespace app_plugin
