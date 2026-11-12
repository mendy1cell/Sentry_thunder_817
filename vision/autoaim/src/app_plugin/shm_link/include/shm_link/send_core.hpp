#pragma once

// Pure encoding + writing core of ShmSendEncoder. Produces the bridge's
// V2bCommand (kind 1 = 0xA5, kind 2 = 0xA6) and SelectedTargetShm from the
// planner's FireResult. There is deliberately NO chassis (0xA4/0xA3) path.

#include <cstdint>
#include <optional>

#include <sentry_hardware_bridge/shm_protocol.hpp>
#include "type/ECSData.hpp"
#include "type/FireResult.hpp"

namespace shm_link
{

// Builds the command a FireResult stands for (cmd_id / stamp left 0).
// Rune mode with no buff found yields nullopt (never zero-fill 0xA6, matching
// SendEncoderPlugin). Otherwise AutoAim -> kind 1.
std::optional<sentry_shm::V2bCommand> make_command(const FireResult &fire);

// Selected target as AutoAim's SelectedTargetData would carry it: ECS summary
// (may be null before the first ECSData) + the planner's tracking result.
sentry_shm::SelectedTargetShm make_selected(const FireResult &fire, const ECSData *ecs);

class SendCore
{
public:
    explicit SendCore(sentry_shm::V2bRegion *region) : region_(region) {}

    // Writer start: new epoch + first heartbeat. Call once per attach.
    void begin_session(std::uint32_t pid, std::uint64_t epoch);
    void beat();

    // Encodes and writes (if applicable). Returns the cmd_id written, 0 if none.
    std::uint64_t write_fire(const FireResult &fire, const ECSData *ecs, std::uint64_t now_mono_ns);

    std::uint64_t commands_written() const noexcept { return cmd_id_; }

private:
    sentry_shm::V2bRegion *region_;
    std::uint64_t cmd_id_ = 0;
    std::uint64_t selected_id_ = 0;
};

}  // namespace shm_link
