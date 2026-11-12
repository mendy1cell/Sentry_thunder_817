#include "shm_link/send_core.hpp"

#include <cstring>

#include "rune/rune_mode.hpp"

namespace shm_link
{
using namespace sentry_shm;

std::optional<V2bCommand> make_command(const FireResult &fire)
{
    V2bCommand cmd{};
    if (rune::isRuneMode(fire.mode))
    {
        if (!fire.is_find_buff)
            return std::nullopt;
        cmd.kind = kCmdKindRune;
        cmd.bits = fire.rune_cmd.fire_advice ? kRuneBitFireAdvice : 0U;
        cmd.f[0] = static_cast<float>(fire.rune_cmd.yaw);
        cmd.f[1] = static_cast<float>(fire.rune_cmd.pitch);
        cmd.f[2] = static_cast<float>(fire.rune_cmd.yaw_diff);
        cmd.f[3] = static_cast<float>(fire.rune_cmd.pitch_diff);
        cmd.f[4] = static_cast<float>(fire.rune_cmd.distance);
        return cmd;
    }
    cmd.kind = kCmdKindVision;
    cmd.bits = pack_vision_bits(fire.target.tracking, fire.target.allow_fire, fire.target.id,
                                fire.target.armors_num);
    for (std::size_t i = 0; i < 12; ++i)
        cmd.f[i] = fire.target.state[i];
    return cmd;
}

SelectedTargetShm make_selected(const FireResult &fire, const ECSData *ecs)
{
    SelectedTargetShm s{};
    if (ecs != nullptr)
    {
        s.enemy_color = ecs->enemy_color == MyColor::Blue ? 1U : 0U;
        s.is_start = ecs->is_start ? 1U : 0U;
        s.is_ready = ecs->is_ready ? 1U : 0U;
        s.yaw = ecs->yaw;
        s.pitch = ecs->pitch;
        s.roll = ecs->roll;
    }
    s.mode = static_cast<std::uint8_t>(fire.mode);
    s.tracking = fire.target.tracking ? 1U : 0U;
    s.id = fire.target.id;
    s.armors_num = fire.target.armors_num;
    for (std::size_t i = 0; i < 12; ++i)
        s.state[i] = fire.target.state[i];
    return s;
}

void SendCore::begin_session(std::uint32_t pid, std::uint64_t epoch)
{
    header_begin_session(region_->header, pid, epoch);
}

void SendCore::beat()
{
    header_beat(region_->header);
}

std::uint64_t SendCore::write_fire(const FireResult &fire, const ECSData *ecs,
                                   std::uint64_t now_mono_ns)
{
    SelectedTargetShm selected = make_selected(fire, ecs);
    selected.update_id = ++selected_id_;
    selected.stamp_mono_ns = now_mono_ns;
    seqlock_write(region_->selected, selected);

    auto cmd = make_command(fire);
    if (!cmd)
        return 0;
    cmd->cmd_id = ++cmd_id_;
    cmd->stamp_mono_ns = now_mono_ns;
    seqlock_write(region_->cmd, *cmd);
    return cmd->cmd_id;
}

}  // namespace shm_link
