#pragma once

// Pure(ish) decoding core of ShmReceiveDecoder: reads the bridge's b2v region
// and produces the same ECSData / ControlSignal / GimbalState / RefereeData the
// serial RmReceiveDecoder produces (it reuses receive_decoder/mapping.hpp by
// rebuilding the equivalent frozen-protocol packet from each ring sample).

#include <cstdint>
#include <optional>
#include <vector>

#include <sentry_hardware_bridge/shm_protocol.hpp>
#include "type/ControlSignal.hpp"
#include "type/ECSData.hpp"
#include "type/GimbalState.hpp"
#include "type/RefereeData.hpp"

namespace shm_link
{

struct ReceiveEvents
{
    std::vector<ECSData> ecs;
    std::vector<ControlSignal> control;
    std::vector<GimbalState> gimbal;
    std::optional<RefereeData> referee;
    void clear()
    {
        ecs.clear();
        control.clear();
        gimbal.clear();
        referee.reset();
    }
};

class ReceiveCore
{
public:
    enum class State : std::uint8_t
    {
        NoRegion,  // nothing mapped
        Stale,     // header invalid, heartbeat > 50 ms old, or epoch 0
        Live,
    };

    // Point at a (new) mapping, or nullptr. Resets epoch/cursor tracking; the
    // next live poll adopts the current epoch and starts at the newest sample.
    void set_region(const sentry_shm::B2vRegion *region);

    // Drop the mapping (bridge object recreated): emits a reset if we were Live.
    void detach(ReceiveEvents &events);

    // One decoding round. Appends to `events`. A transition Live->Stale, or a
    // changed writer epoch while Live, emits one ControlSignal{reset_tracker}.
    State poll(std::uint64_t now_mono_ns, bool referee_enabled, ReceiveEvents &events);

    State state() const noexcept { return state_; }
    std::uint64_t epoch() const noexcept { return epoch_; }
    std::uint64_t samples_decoded() const noexcept { return samples_decoded_; }
    std::uint64_t resets_emitted() const noexcept { return resets_emitted_; }

    // Mapping helpers (also used directly by tests).
    static ECSData make_ecs(const sentry_shm::AttitudeSample &sample,
                            std::optional<bool> referee_team_color);
    static GimbalState make_gimbal(const sentry_shm::AttitudeSample &sample);
    static RefereeData make_referee(const sentry_shm::RefereeSnapshot &snapshot);

private:
    void emit_reset(ReceiveEvents &events);
    void handle_sample(const sentry_shm::AttitudeSample &sample, ReceiveEvents &events);

    const sentry_shm::B2vRegion *region_ = nullptr;
    State state_ = State::NoRegion;
    std::uint64_t epoch_ = 0;
    std::uint64_t cursor_ = 0;  // last ring index consumed
    std::uint64_t referee_update_id_ = 0;
    std::optional<MyColor> previous_color_;
    bool last_rune_enable_ = false;
    std::optional<bool> referee_team_color_;
    std::uint64_t samples_decoded_ = 0;
    std::uint64_t resets_emitted_ = 0;
};

}  // namespace shm_link
