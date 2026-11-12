#include "shm_link/receive_core.hpp"

#include <chrono>

#include "protocol/packet.hpp"
#include "receive_decoder/mapping.hpp"

namespace shm_link
{
using namespace sentry_shm;

namespace
{
timetool::Timestamp to_timestamp(std::uint64_t real_ns)
{
    return timetool::Timestamp(std::chrono::duration_cast<std::chrono::system_clock::duration>(
        std::chrono::nanoseconds(static_cast<std::int64_t>(real_ns))));
}

frame_protocol::ReceivePacketVision vision_packet(const AttitudeSample &s)
{
    frame_protocol::ReceivePacketVision p{};
    p.detect_color = (s.flags & kAttFlagDetectBlue) != 0U ? 1 : 0;
    p.reset_tracker = (s.flags & kAttFlagResetTracker) != 0U;
    p.rune_enable = (s.flags & kAttFlagRuneEnable) != 0U;
    p.roll = s.roll;
    p.pitch = s.pitch;
    p.yaw = s.yaw;
    return p;
}
}  // namespace

ECSData ReceiveCore::make_ecs(const AttitudeSample &sample, std::optional<bool> team_color)
{
    return receive_decoder::to_ecs_data(vision_packet(sample), to_timestamp(sample.rx_real_ns),
                                        team_color);
}

GimbalState ReceiveCore::make_gimbal(const AttitudeSample &sample)
{
    frame_protocol::ReceivePacketGimbalState p{};
    p.small_yaw_ready = (sample.flags & kAttFlagSmallYawReady) != 0U;
    p.roll = sample.gimbal_roll;
    p.pitch = sample.gimbal_pitch;
    p.small_yaw_abs = sample.small_yaw_abs;
    p.big_yaw_abs = sample.big_yaw_abs;
    p.small_yaw_rel = sample.small_yaw_rel;
    return receive_decoder::to_gimbal_state(p);
}

RefereeData ReceiveCore::make_referee(const RefereeSnapshot &s)
{
    RefereeData data{};
    if ((s.valid_mask & kRefValidHp) != 0U)
    {
        frame_protocol::ReceivePacketAllRobotHP p{};
        p.red_1_robot_hp = s.robot_hp[0];
        p.red_2_robot_hp = s.robot_hp[1];
        p.red_3_robot_hp = s.robot_hp[2];
        p.red_4_robot_hp = s.robot_hp[3];
        p.red_5_robot_hp = s.robot_hp[4];
        p.red_7_robot_hp = s.robot_hp[5];
        p.red_outpost_hp = s.robot_hp[6];
        p.red_base_hp = s.robot_hp[7];
        p.blue_1_robot_hp = s.robot_hp[8];
        p.blue_2_robot_hp = s.robot_hp[9];
        p.blue_3_robot_hp = s.robot_hp[10];
        p.blue_4_robot_hp = s.robot_hp[11];
        p.blue_5_robot_hp = s.robot_hp[12];
        p.blue_7_robot_hp = s.robot_hp[13];
        p.blue_outpost_hp = s.robot_hp[14];
        p.blue_base_hp = s.robot_hp[15];
        data = receive_decoder::apply_robot_hp(data, p);
    }
    if ((s.valid_mask & kRefValidGame) != 0U)
    {
        frame_protocol::ReceivePacketGameStatus p{};
        p.game_progress = s.game_progress;
        p.stage_remain_time = s.stage_remain_time;
        data = receive_decoder::apply_game_status(data, p);
    }
    if ((s.valid_mask & kRefValidRobot) != 0U)
    {
        frame_protocol::ReceivePacketRobotStatus p{};
        p.robot_id = s.robot_id;
        p.current_hp = s.current_hp;
        p.shooter_heat = s.shooter_heat;
        p.team_color = s.team_color != 0U;
        p.is_attacked = s.is_attacked != 0U;
        data = receive_decoder::apply_robot_status(data, p);
    }
    return data;
}

void ReceiveCore::set_region(const B2vRegion *region)
{
    region_ = region;
    state_ = region == nullptr ? State::NoRegion : State::Stale;
    epoch_ = 0;
    cursor_ = 0;
    referee_update_id_ = 0;
}

void ReceiveCore::detach(ReceiveEvents &events)
{
    if (state_ == State::Live)
        emit_reset(events);
    set_region(nullptr);
}

void ReceiveCore::emit_reset(ReceiveEvents &events)
{
    ControlSignal signal{};
    signal.detect_color = previous_color_.value_or(MyColor::Red);
    signal.detect_color_changed = false;
    signal.reset_tracker = true;
    signal.rune_enable = last_rune_enable_;
    events.control.push_back(signal);
    ++resets_emitted_;
}

void ReceiveCore::handle_sample(const AttitudeSample &sample, ReceiveEvents &events)
{
    ++samples_decoded_;
    if (sample.source == 0x5AU)
    {
        const auto packet = vision_packet(sample);
        const ControlSignal signal =
            receive_decoder::to_control_signal(packet, previous_color_, referee_team_color_);
        previous_color_ = signal.detect_color;
        last_rune_enable_ = signal.rune_enable;
        events.ecs.push_back(make_ecs(sample, referee_team_color_));
        events.control.push_back(signal);
    }
    else if (sample.source == 0x5EU)
    {
        events.gimbal.push_back(make_gimbal(sample));
    }
}

ReceiveCore::State ReceiveCore::poll(std::uint64_t now_mono_ns, bool referee_enabled,
                                     ReceiveEvents &events)
{
    if (region_ == nullptr)
    {
        state_ = State::NoRegion;
        return state_;
    }
    const auto &header = region_->header;
    const bool header_ok =
        header_check(header, kMagicB2v, static_cast<std::uint32_t>(sizeof(B2vRegion))) ==
        HeaderCheck::ok;
    const std::uint64_t epoch = header.epoch.load(std::memory_order_acquire);
    const bool alive =
        header_ok && epoch != 0U && header_alive(header, now_mono_ns, kHeartbeatTimeoutNs);

    if (!alive)
    {
        if (state_ == State::Live)
            emit_reset(events);
        state_ = State::Stale;
        return state_;
    }

    const std::uint64_t count = ring_count(region_->ring);
    if (epoch != epoch_)
    {
        const bool had_session = epoch_ != 0U;
        if (had_session && state_ == State::Live)
            emit_reset(events);  // restart seen without an intervening stale poll
        epoch_ = epoch;
        cursor_ = count;  // history belongs to another session / is too old: new samples only
        referee_update_id_ = 0;
        referee_team_color_.reset();
        previous_color_.reset();
    }
    state_ = State::Live;

    // Referee first: the freshest team colour must be merged into this round's samples.
    RefereeSnapshot snapshot;
    if (seqlock_read(region_->referee, snapshot) && snapshot.update_id != 0U &&
        snapshot.update_id != referee_update_id_)
    {
        referee_update_id_ = snapshot.update_id;
        if ((snapshot.valid_mask & kRefValidRobot) != 0U)
            referee_team_color_ = snapshot.team_color != 0U;  // not gated by the referee switch
        if (referee_enabled)
            events.referee = make_referee(snapshot);
    }

    if (count < cursor_)
        cursor_ = count;
    if (count - cursor_ >= kAttitudeRingSize)
        cursor_ = count - kAttitudeRingSize;  // overrun: oldest still readable is count-63
    for (std::uint64_t index = cursor_ + 1U; index <= count; ++index)
    {
        AttitudeSample sample;
        if (ring_read(region_->ring, index, sample))
            handle_sample(sample, events);
    }
    cursor_ = count;

    return state_;
}

}  // namespace shm_link
