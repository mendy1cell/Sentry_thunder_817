// Shared-memory link to the Sentry hardware_bridge (nav-vision-refactor-plan 4.3):
//   1) attitude interpolation (normal, yaw wrap, out of range, extrapolation limit, offset)
//   2) ShmSendEncoder core: V2bCommand bits/floats vs the serial encoder; no chassis path
//   3) ShmReceiveDecoder core: synthetic ring sample -> same ECSData/ControlSignal/GimbalState
//      the serial decoder produces for the equivalent packet; stale/epoch/reset handling
//   4) config parsing, region attach validation
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <unistd.h>

#include "packet_encoder.hpp"
#include "protocol/packet.hpp"
#include "receive_decoder/mapping.hpp"
#include "shm_link/attitude_interp.hpp"
#include "shm_link/attitude_source.hpp"
#include "shm_link/receive_core.hpp"
#include "shm_link/send_core.hpp"
#include "shm_link/shm_config.hpp"
#include "shm_link/shm_map.hpp"

using namespace shm_link;
using namespace sentry_shm;

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr std::uint64_t kMs = 1'000'000ULL;

std::vector<AttitudePoint> ramp(int n, std::uint64_t t0, std::uint64_t step_ns, double yaw0,
                                double yaw_step)
{
    std::vector<AttitudePoint> pts;
    for (int i = 0; i < n; ++i)
        pts.push_back({t0 + static_cast<std::uint64_t>(i) * step_ns, 0.1 * i, -0.2 * i,
                       yaw0 + yaw_step * i});
    return pts;
}

template <class T>
std::unique_ptr<T> zeroed()
{
    auto p = std::make_unique<T>();
    std::memset(static_cast<void *>(p.get()), 0, sizeof(T));
    return p;
}
}  // namespace

// ----------------------------------------------------------- interpolation --

TEST(AttitudeInterp, BracketedLinear)
{
    const auto pts = ramp(5, 1000 * kMs, 5 * kMs, 0.0, 0.01);  // t=1000,1005,...
    const auto r = interpolate_attitude(pts, 1007 * kMs + 500'000, InterpConfig{});
    ASSERT_EQ(r.status, InterpStatus::Ok);
    EXPECT_NEAR(r.yaw, 0.01 + 0.01 * 0.5, 1e-12);
    EXPECT_NEAR(r.roll, 0.1 + 0.1 * 0.5, 1e-12);
    EXPECT_NEAR(r.pitch, -0.2 - 0.2 * 0.5, 1e-12);
}

TEST(AttitudeInterp, ExactSampleTimes)
{
    const auto pts = ramp(4, 1000 * kMs, 5 * kMs, 0.0, 0.01);
    for (int i = 0; i < 4; ++i)
    {
        const auto r = interpolate_attitude(pts, pts[i].t_real_ns, InterpConfig{});
        ASSERT_TRUE(r.usable());
        EXPECT_NEAR(r.yaw, pts[i].yaw, 1e-12);
    }
}

TEST(AttitudeInterp, YawWrapAtPi)
{
    std::vector<AttitudePoint> pts = {{1000 * kMs, 0, 0, kPi - 0.05}, {1010 * kMs, 0, 0, -kPi + 0.05}};
    const auto mid = interpolate_attitude(pts, 1005 * kMs, InterpConfig{});
    ASSERT_EQ(mid.status, InterpStatus::Ok);
    // shortest way through +-pi: result is +-pi, never ~0
    EXPECT_NEAR(std::fabs(mid.yaw), kPi, 1e-9);
    const auto q = interpolate_attitude(pts, 1002 * kMs + 500'000, InterpConfig{});
    EXPECT_NEAR(q.yaw, kPi - 0.025, 1e-9);
    const auto q2 = interpolate_attitude(pts, 1007 * kMs + 500'000, InterpConfig{});
    EXPECT_NEAR(q2.yaw, -kPi + 0.025, 1e-9);
    // the other direction
    std::vector<AttitudePoint> rev = {{1000 * kMs, 0, 0, -kPi + 0.05}, {1010 * kMs, 0, 0, kPi - 0.05}};
    const auto r = interpolate_attitude(rev, 1002 * kMs + 500'000, InterpConfig{});
    EXPECT_NEAR(r.yaw, -kPi + 0.025, 1e-9);
}

TEST(AttitudeInterp, OutOfRangeIsStale)
{
    const auto pts = ramp(4, 1000 * kMs, 5 * kMs, 0.0, 0.01);  // 1000..1015
    EXPECT_EQ(interpolate_attitude(pts, 999 * kMs, InterpConfig{}).status, InterpStatus::TooOld);
    EXPECT_EQ(interpolate_attitude(pts, 1015 * kMs + 10 * kMs + 1, InterpConfig{}).status,
              InterpStatus::TooNew);
    EXPECT_EQ(interpolate_attitude({}, 1000 * kMs, InterpConfig{}).status, InterpStatus::Empty);
    EXPECT_FALSE(interpolate_attitude(pts, 999 * kMs, InterpConfig{}).usable());
}

TEST(AttitudeInterp, ExtrapolationLimit)
{
    const auto pts = ramp(4, 1000 * kMs, 5 * kMs, 0.0, 0.01);  // newest t=1015 yaw=0.03
    const auto r = interpolate_attitude(pts, 1015 * kMs + 4 * kMs, InterpConfig{});
    ASSERT_EQ(r.status, InterpStatus::Extrapolated);
    EXPECT_NEAR(r.yaw, 0.03 + 0.01 * (4.0 / 5.0), 1e-9);
    // exactly at the limit is still usable, one ns beyond is stale
    EXPECT_TRUE(interpolate_attitude(pts, 1015 * kMs + 10 * kMs, InterpConfig{}).usable());
    EXPECT_EQ(interpolate_attitude(pts, 1015 * kMs + 10 * kMs + 1, InterpConfig{}).status,
              InterpStatus::TooNew);
    // tighter configured limit
    InterpConfig tight;
    tight.max_extrapolation_s = 0.002;
    EXPECT_EQ(interpolate_attitude(pts, 1015 * kMs + 3 * kMs, tight).status, InterpStatus::TooNew);
}

TEST(AttitudeInterp, TimeOffsetShiftsLookup)
{
    const auto pts = ramp(5, 1000 * kMs, 5 * kMs, 0.0, 0.01);
    InterpConfig cfg;
    cfg.time_offset_s = 0.005;  // lookup = image + 5 ms
    const auto r = interpolate_attitude(pts, 1002 * kMs + 500'000, cfg);
    ASSERT_EQ(r.status, InterpStatus::Ok);
    EXPECT_NEAR(r.yaw, 0.01 + 0.01 * 0.5, 1e-12);
    EXPECT_EQ(r.lookup_ns, static_cast<std::int64_t>(1007 * kMs + 500'000));
    cfg.time_offset_s = -0.010;
    EXPECT_EQ(interpolate_attitude(pts, 1005 * kMs, cfg).status, InterpStatus::TooOld);
}

TEST(AttitudeInterp, SinglePointHoldsWithinLimit)
{
    std::vector<AttitudePoint> one = {{1000 * kMs, 0.1, 0.2, 0.3}};
    const auto r = interpolate_attitude(one, 1004 * kMs, InterpConfig{});
    ASSERT_EQ(r.status, InterpStatus::Extrapolated);
    EXPECT_DOUBLE_EQ(r.yaw, 0.3);
}

TEST(AttitudeInterp, WrapPi)
{
    EXPECT_NEAR(wrap_pi(3 * kPi), kPi, 1e-12);
    EXPECT_NEAR(wrap_pi(-3 * kPi + 0.1), -kPi + 0.1, 1e-12);
    EXPECT_NEAR(wrap_pi(0.5), 0.5, 1e-15);
}

TEST(AttitudeInterp, CollectsOnlyVisionSourcedSamplesInOrder)
{
    auto ring_region = zeroed<B2vRegion>();
    auto &ring = ring_region->ring;
    for (int i = 0; i < 100; ++i)  // wraps the 64-slot ring
    {
        AttitudeSample s{};
        s.rx_real_ns = 1000 * kMs + static_cast<std::uint64_t>(i) * kMs;
        s.yaw = static_cast<float>(i);
        s.source = (i % 2 == 0) ? 0x5AU : 0x5EU;
        s.flags = kAttFlagHaveVision;
        ring_push(ring, s);
    }
    std::vector<AttitudePoint> pts;
    collect_vision_points(ring, pts);
    ASSERT_GT(pts.size(), 20U);
    ASSERT_LE(pts.size(), 32U);
    for (std::size_t i = 1; i < pts.size(); ++i)
    {
        EXPECT_GT(pts[i].t_real_ns, pts[i - 1].t_real_ns);
        EXPECT_EQ(static_cast<int>(pts[i].yaw) % 2, 0);  // only 0x5A samples (even i)
    }
    EXPECT_EQ(pts.back().yaw, 98.0);
}

// ---------------------------------------------------------------- send core --

TEST(ShmSend, VisionCommandMatchesSerialEncoder)
{
    FireResult fire{};
    fire.mode = AimMode::AutoAim;
    fire.target.tracking = true;
    fire.target.allow_fire = true;
    fire.target.id = 3;
    fire.target.armors_num = 4;
    for (int i = 0; i < 12; ++i)
        fire.target.state[i] = 1.5F + static_cast<float>(i);

    const auto cmd = make_command(fire);
    ASSERT_TRUE(cmd.has_value());
    EXPECT_EQ(cmd->kind, kCmdKindVision);
    EXPECT_EQ(cmd->bits, 143);  // 1 | 2 | 3<<2 | 4<<5
    EXPECT_EQ(cmd->bits, pack_vision_bits(true, true, 3, 4));
    for (int i = 0; i < 12; ++i)
        EXPECT_EQ(cmd->f[i], 1.5F + static_cast<float>(i));

    // identical to what the serial path would put on the wire
    const auto frame = send_encoder::PacketEncoder::encode_vision(fire);
    const auto serial = frame_protocol::fromVector<frame_protocol::SendPacketVision>(frame);
    const std::uint8_t byte1 = frame[1];
    EXPECT_EQ(cmd->bits, byte1);
    EXPECT_EQ(cmd->f[0], serial.x);
    EXPECT_EQ(cmd->f[3], serial.yaw);
    EXPECT_EQ(cmd->f[7], serial.v_yaw);
    EXPECT_EQ(cmd->f[10], serial.dz);
    EXPECT_EQ(cmd->f[11], serial.dz2);
}

TEST(ShmSend, NotTrackingBits)
{
    FireResult fire{};
    fire.mode = AimMode::AutoAim;
    const auto cmd = make_command(fire);
    ASSERT_TRUE(cmd.has_value());
    EXPECT_EQ(cmd->bits, 0);
    EXPECT_EQ(cmd->kind, kCmdKindVision);
}

TEST(ShmSend, RuneCommandMatchesSerialEncoder)
{
    FireResult fire{};
    fire.mode = AimMode::SmallRune;
    fire.is_find_buff = true;
    fire.rune_cmd = {0.1, -0.2, 0.3, -0.4, 5.5, true};
    const auto cmd = make_command(fire);
    ASSERT_TRUE(cmd.has_value());
    EXPECT_EQ(cmd->kind, kCmdKindRune);
    EXPECT_EQ(cmd->bits, kRuneBitFireAdvice);
    const auto serial = frame_protocol::fromVector<frame_protocol::SendPacketRune>(
        send_encoder::PacketEncoder::encode_rune(fire));
    EXPECT_EQ(cmd->f[0], serial.yaw);
    EXPECT_EQ(cmd->f[1], serial.pitch);
    EXPECT_EQ(cmd->f[2], serial.yaw_diff);
    EXPECT_EQ(cmd->f[3], serial.pitch_diff);
    EXPECT_EQ(cmd->f[4], serial.distance);
    for (int i = 5; i < 12; ++i)
        EXPECT_EQ(cmd->f[i], 0.0F);

    fire.is_find_buff = false;  // never zero-fill 0xA6
    EXPECT_FALSE(make_command(fire).has_value());
}

TEST(ShmSend, WriteFireSequenceAndSelectedTarget)
{
    auto region = zeroed<V2bRegion>();
    SendCore core(region.get());
    core.begin_session(4242, 777);
    EXPECT_EQ(region->header.writer_pid.load(), 4242U);
    EXPECT_EQ(region->header.epoch.load(), 777U);
    core.beat();
    EXPECT_TRUE(header_alive(region->header, now_mono_ns(), kHeartbeatTimeoutNs));

    ECSData ecs{};
    ecs.enemy_color = MyColor::Blue;
    ecs.mode = AimMode::AutoAim;
    ecs.is_start = true;
    ecs.is_ready = false;
    ecs.yaw = 1.25;
    ecs.pitch = -0.5;
    ecs.roll = 0.125;

    FireResult fire{};
    fire.mode = AimMode::AutoAim;
    fire.target.tracking = true;
    fire.target.id = 6;
    fire.target.armors_num = 2;
    fire.target.state[3] = 0.75F;

    EXPECT_EQ(core.write_fire(fire, &ecs, 1000), 1U);
    EXPECT_EQ(core.write_fire(fire, nullptr, 2000), 2U);

    V2bCommand cmd;
    ASSERT_TRUE(seqlock_read(region->cmd, cmd));
    EXPECT_EQ(cmd.cmd_id, 2U);
    EXPECT_EQ(cmd.stamp_mono_ns, 2000U);

    SelectedTargetShm sel;
    ASSERT_TRUE(seqlock_read(region->selected, sel));
    EXPECT_EQ(sel.update_id, 2U);
    EXPECT_EQ(sel.tracking, 1);
    EXPECT_EQ(sel.id, 6);
    EXPECT_EQ(sel.armors_num, 2);
    EXPECT_EQ(sel.state[3], 0.75F);
    EXPECT_EQ(sel.mode, static_cast<std::uint8_t>(AimMode::AutoAim));

    // with ecs: summary fields propagate
    core.write_fire(fire, &ecs, 3000);
    ASSERT_TRUE(seqlock_read(region->selected, sel));
    EXPECT_EQ(sel.enemy_color, 1);
    EXPECT_EQ(sel.is_start, 1);
    EXPECT_EQ(sel.is_ready, 0);
    EXPECT_DOUBLE_EQ(sel.yaw, 1.25);
    EXPECT_DOUBLE_EQ(sel.pitch, -0.5);
    EXPECT_DOUBLE_EQ(sel.roll, 0.125);
}

TEST(ShmSend, RuneWithoutTargetWritesNoCommand)
{
    auto region = zeroed<V2bRegion>();
    SendCore core(region.get());
    FireResult fire{};
    fire.mode = AimMode::BigRune;
    fire.is_find_buff = false;
    EXPECT_EQ(core.write_fire(fire, nullptr, 1), 0U);
    V2bCommand cmd;
    ASSERT_TRUE(seqlock_read(region->cmd, cmd));
    EXPECT_EQ(cmd.cmd_id, 0U);
    EXPECT_EQ(cmd.kind, kCmdKindNone);
}

TEST(ShmSend, NoChassisPathInSources)
{
    // The shm sender must never produce 0xA4/0xA3: no chassis types, topics or
    // encoders may appear in its sources.
    const std::string root = SHM_TEST_SOURCE_ROOT;
    const char *files[] = {"/src/app_plugin/send_encoder/src/ShmSendEncoder.cpp",
                           "/src/app_plugin/send_encoder/include/ShmSendEncoder.hpp",
                           "/src/app_plugin/shm_link/src/send_core.cpp",
                           "/src/app_plugin/shm_link/include/shm_link/send_core.hpp"};
    const char *forbidden[] = {"kChassisCmd", "ChassisCommand", "encode_chassis",
                               "encode_robot_control", "SerialPort", "chassis_cmd"};
    for (const char *file : files)
    {
        std::ifstream in(root + file);
        ASSERT_TRUE(in.good()) << file;
        std::stringstream buffer;
        buffer << in.rdbuf();
        const std::string text = buffer.str();
        for (const char *word : forbidden)
            EXPECT_EQ(text.find(word), std::string::npos) << file << " mentions " << word;
    }
}

// ------------------------------------------------------------- receive core --

namespace
{
AttitudeSample vision_sample(std::uint64_t real_ns, bool blue, bool reset, bool rune, float roll,
                             float pitch, float yaw)
{
    AttitudeSample s{};
    s.rx_real_ns = real_ns;
    s.roll = roll;
    s.pitch = pitch;
    s.yaw = yaw;
    s.flags = kAttFlagHaveVision | (blue ? kAttFlagDetectBlue : 0U) |
              (reset ? kAttFlagResetTracker : 0U) | (rune ? kAttFlagRuneEnable : 0U);
    s.source = 0x5AU;
    return s;
}

void start_session(B2vRegion &region, std::uint64_t epoch)
{
    header_init(region.header, kMagicB2v, static_cast<std::uint32_t>(sizeof(B2vRegion)));
    header_begin_session(region.header, 1, epoch);
}
}  // namespace

TEST(ShmReceive, VisionSampleEqualsSerialDecoderOutput)
{
    auto region = zeroed<B2vRegion>();
    start_session(*region, 5);
    ReceiveCore core;
    core.set_region(region.get());
    ReceiveEvents ev;
    ASSERT_EQ(core.poll(now_mono_ns(), true, ev), ReceiveCore::State::Live);  // adopt epoch

    const std::uint64_t t = 1'700'000'000'123'456'789ULL;
    ring_push(region->ring, vision_sample(t, true, true, true, 0.25F, -0.125F, 2.5F));
    header_beat(region->header);
    ASSERT_EQ(core.poll(now_mono_ns(), true, ev), ReceiveCore::State::Live);
    ASSERT_EQ(ev.ecs.size(), 1U);
    ASSERT_EQ(ev.control.size(), 1U);

    // the serial decoder's result for the equivalent 0x5A packet
    frame_protocol::ReceivePacketVision p{};
    p.detect_color = 1;
    p.reset_tracker = true;
    p.rune_enable = true;
    p.roll = 0.25F;
    p.pitch = -0.125F;
    p.yaw = 2.5F;
    const timetool::Timestamp recv(std::chrono::duration_cast<std::chrono::system_clock::duration>(
        std::chrono::nanoseconds(t)));
    const ECSData want = receive_decoder::to_ecs_data(p, recv, std::nullopt);
    const ControlSignal want_sig = receive_decoder::to_control_signal(p, std::nullopt, std::nullopt);

    const ECSData &got = ev.ecs[0];
    EXPECT_EQ(got.enemy_color, want.enemy_color);
    EXPECT_EQ(got.mode, want.mode);
    EXPECT_EQ(got.mode, AimMode::SmallRune);
    EXPECT_EQ(got.is_start, want.is_start);
    EXPECT_EQ(got.is_ready, want.is_ready);
    EXPECT_EQ(got.yaw, want.yaw);
    EXPECT_EQ(got.pitch, want.pitch);
    EXPECT_EQ(got.roll, want.roll);
    EXPECT_EQ(got.timestamp, want.timestamp);
    const ControlSignal &sig = ev.control[0];
    EXPECT_EQ(sig.detect_color, want_sig.detect_color);
    EXPECT_EQ(sig.detect_color_changed, want_sig.detect_color_changed);
    EXPECT_TRUE(sig.reset_tracker);
    EXPECT_EQ(sig.rune_enable, want_sig.rune_enable);
}

TEST(ShmReceive, GimbalSampleEqualsSerialDecoderOutput)
{
    auto region = zeroed<B2vRegion>();
    start_session(*region, 5);
    ReceiveCore core;
    core.set_region(region.get());
    ReceiveEvents ev;
    core.poll(now_mono_ns(), true, ev);

    AttitudeSample s{};
    s.rx_real_ns = 42;
    s.gimbal_roll = 0.5F;
    s.gimbal_pitch = -0.25F;
    s.small_yaw_abs = 1.0F;
    s.big_yaw_abs = -2.0F;
    s.small_yaw_rel = 0.75F;
    s.flags = kAttFlagHaveGimbal | kAttFlagSmallYawReady;
    s.source = 0x5EU;
    ring_push(region->ring, s);
    header_beat(region->header);
    core.poll(now_mono_ns(), true, ev);
    ASSERT_EQ(ev.gimbal.size(), 1U);
    EXPECT_TRUE(ev.ecs.empty());  // a 0x5E sample must not republish ECSData

    frame_protocol::ReceivePacketGimbalState p{};
    p.small_yaw_ready = true;
    p.roll = 0.5F;
    p.pitch = -0.25F;
    p.small_yaw_abs = 1.0F;
    p.big_yaw_abs = -2.0F;
    p.small_yaw_rel = 0.75F;
    const GimbalState want = receive_decoder::to_gimbal_state(p);
    const GimbalState &got = ev.gimbal[0];
    EXPECT_EQ(got.small_yaw_ready, want.small_yaw_ready);
    EXPECT_EQ(got.roll, want.roll);
    EXPECT_EQ(got.pitch, want.pitch);
    EXPECT_EQ(got.small_yaw_abs, want.small_yaw_abs);
    EXPECT_EQ(got.big_yaw_abs, want.big_yaw_abs);
    EXPECT_EQ(got.small_yaw_rel, want.small_yaw_rel);
}

TEST(ShmReceive, RefereeSnapshotAndEnemyColorMerge)
{
    auto region = zeroed<B2vRegion>();
    start_session(*region, 5);
    ReceiveCore core;
    core.set_region(region.get());
    ReceiveEvents ev;
    core.poll(now_mono_ns(), true, ev);

    RefereeSnapshot snap{};
    snap.update_id = 1;
    for (int i = 0; i < 16; ++i)
        snap.robot_hp[i] = static_cast<std::uint16_t>(100 + i);
    snap.game_progress = 4;
    snap.stage_remain_time = 321;
    snap.robot_id = 7;
    snap.current_hp = 400;
    snap.shooter_heat = 55;
    snap.team_color = 0;  // own team red -> enemy blue (referee wins over 0x5A detect_color)
    snap.is_attacked = 1;
    snap.valid_mask = kRefValidHp | kRefValidGame | kRefValidRobot;
    seqlock_write(region->referee, snap);
    ring_push(region->ring, vision_sample(10, /*blue=*/false, false, false, 0, 0, 0));
    header_beat(region->header);
    core.poll(now_mono_ns(), true, ev);

    ASSERT_TRUE(ev.referee.has_value());
    EXPECT_EQ(ev.referee->red_1_robot_hp, 100);
    EXPECT_EQ(ev.referee->red_base_hp, 107);
    EXPECT_EQ(ev.referee->blue_1_robot_hp, 108);
    EXPECT_EQ(ev.referee->blue_base_hp, 115);
    EXPECT_EQ(ev.referee->game_progress, 4);
    EXPECT_EQ(ev.referee->stage_remain_time, 321);
    EXPECT_EQ(ev.referee->robot_id, 7);
    EXPECT_EQ(ev.referee->current_hp, 400);
    EXPECT_EQ(ev.referee->shooter_heat, 55);
    EXPECT_FALSE(ev.referee->team_color);
    EXPECT_TRUE(ev.referee->is_attacked);
    ASSERT_EQ(ev.ecs.size(), 1U);
    EXPECT_EQ(ev.ecs[0].enemy_color, MyColor::Blue);  // referee merge, detect_color said red

    // same update_id is not republished; disabled switch still tracks team colour
    ev.clear();
    core.poll(now_mono_ns(), true, ev);
    EXPECT_FALSE(ev.referee.has_value());
}

TEST(ShmReceive, PublishesOnlyNewSamplesAndSkipsHistory)
{
    auto region = zeroed<B2vRegion>();
    start_session(*region, 5);
    for (int i = 0; i < 10; ++i)  // history before we attach
        ring_push(region->ring, vision_sample(static_cast<std::uint64_t>(i + 1), false, false, false, 0, 0, 0));
    ReceiveCore core;
    core.set_region(region.get());
    ReceiveEvents ev;
    core.poll(now_mono_ns(), true, ev);
    EXPECT_TRUE(ev.ecs.empty());  // adopted epoch, history ignored
    core.poll(now_mono_ns(), true, ev);
    EXPECT_TRUE(ev.ecs.empty());

    for (int i = 0; i < 3; ++i)
        ring_push(region->ring, vision_sample(100 + static_cast<std::uint64_t>(i), false, false, false, 0, 0, static_cast<float>(i)));
    header_beat(region->header);
    core.poll(now_mono_ns(), true, ev);
    ASSERT_EQ(ev.ecs.size(), 3U);
    EXPECT_EQ(ev.ecs[2].yaw, 2.0);
    ev.clear();
    core.poll(now_mono_ns(), true, ev);
    EXPECT_TRUE(ev.ecs.empty());
}

TEST(ShmReceive, StaleHeartbeatPublishesOneResetThenResumes)
{
    auto region = zeroed<B2vRegion>();
    start_session(*region, 5);
    ReceiveCore core;
    core.set_region(region.get());
    ReceiveEvents ev;
    core.poll(now_mono_ns(), true, ev);
    ASSERT_EQ(core.state(), ReceiveCore::State::Live);

    // heartbeat older than 50 ms
    region->header.heartbeat_mono_ns.store(now_mono_ns() - 60 * kMs);
    EXPECT_EQ(core.poll(now_mono_ns(), true, ev), ReceiveCore::State::Stale);
    ASSERT_EQ(ev.control.size(), 1U);
    EXPECT_TRUE(ev.control[0].reset_tracker);
    ev.clear();
    EXPECT_EQ(core.poll(now_mono_ns(), true, ev), ReceiveCore::State::Stale);
    EXPECT_TRUE(ev.control.empty());  // only once

    // samples written while stale are not published
    ring_push(region->ring, vision_sample(1, false, false, false, 0, 0, 1));
    core.poll(now_mono_ns(), true, ev);
    EXPECT_TRUE(ev.ecs.empty());

    header_beat(region->header);  // bridge is back, same epoch
    EXPECT_EQ(core.poll(now_mono_ns(), true, ev), ReceiveCore::State::Live);
    EXPECT_EQ(core.resets_emitted(), 1U);
}

TEST(ShmReceive, EpochChangeWhileLiveResetsAndSkipsOldSamples)
{
    auto region = zeroed<B2vRegion>();
    start_session(*region, 5);
    ReceiveCore core;
    core.set_region(region.get());
    ReceiveEvents ev;
    core.poll(now_mono_ns(), true, ev);

    ring_push(region->ring, vision_sample(1, false, false, false, 0, 0, 1));
    header_beat(region->header);
    // restart without us seeing a stale poll: new epoch, ring continues
    region->header.epoch.store(6);
    core.poll(now_mono_ns(), true, ev);
    EXPECT_EQ(core.epoch(), 6U);
    ASSERT_EQ(ev.control.size(), 1U);
    EXPECT_TRUE(ev.control[0].reset_tracker);
    EXPECT_TRUE(ev.ecs.empty());
    EXPECT_EQ(core.resets_emitted(), 1U);
}

TEST(ShmReceive, DetachWhileLiveEmitsReset)
{
    auto region = zeroed<B2vRegion>();
    start_session(*region, 5);
    ReceiveCore core;
    core.set_region(region.get());
    ReceiveEvents ev;
    core.poll(now_mono_ns(), true, ev);
    core.detach(ev);
    ASSERT_EQ(ev.control.size(), 1U);
    EXPECT_TRUE(ev.control[0].reset_tracker);
    EXPECT_EQ(core.state(), ReceiveCore::State::NoRegion);
}

TEST(ShmReceive, RejectsBadHeader)
{
    auto region = zeroed<B2vRegion>();
    start_session(*region, 5);
    region->header.version = 99;
    ReceiveCore core;
    core.set_region(region.get());
    ReceiveEvents ev;
    EXPECT_EQ(core.poll(now_mono_ns(), true, ev), ReceiveCore::State::Stale);
}

// -------------------------------------------------------------- mapper/etc --

TEST(ShmMap, AttachValidatesHeaderAndDetectsRecreate)
{
    const std::string name = "/autoaim_shm_test_" + std::to_string(::getpid());
    std::string err;
    auto creator = ShmMap::create(name, sizeof(B2vRegion), err);
    ASSERT_TRUE(creator) << err;
    // header not initialised -> rejected
    EXPECT_FALSE(attach_region<B2vRegion>(name, kMagicB2v, false, err));
    header_init(static_cast<B2vRegion *>(creator->data())->header, kMagicB2v, sizeof(B2vRegion));
    auto reader = attach_region<B2vRegion>(name, kMagicB2v, false, err);
    ASSERT_TRUE(reader) << err;
    EXPECT_TRUE(reader->still_current());
    EXPECT_FALSE(attach_region<B2vRegion>(name, kMagicV2b, false, err));  // wrong magic
    EXPECT_FALSE(ShmMap::attach(name, sizeof(B2vRegion) + 8, false, err));  // wrong size

    creator.reset();  // unlink
    EXPECT_FALSE(reader->still_current());
    auto again = ShmMap::create(name, sizeof(B2vRegion), err);
    ASSERT_TRUE(again);
    EXPECT_FALSE(reader->still_current());  // different object under the same name
}

TEST(ShmAttitudeSource, LooksUpFromRegionAndRespectsHeartbeat)
{
    const std::string name = "/autoaim_shm_test_att_" + std::to_string(::getpid());
    std::string err;
    auto creator = ShmMap::create(name, sizeof(B2vRegion), err);
    ASSERT_TRUE(creator) << err;
    auto &region = *static_cast<B2vRegion *>(creator->data());
    header_init(region.header, kMagicB2v, sizeof(B2vRegion));
    header_begin_session(region.header, 1, 9);
    const std::uint64_t base = now_real_ns();
    for (int i = 0; i < 20; ++i)
        ring_push(region.ring, vision_sample(base + static_cast<std::uint64_t>(i) * 5 * kMs, false,
                                             false, false, 0, 0, 0.01F * static_cast<float>(i)));
    ShmLinkConfig cfg;
    cfg.b2v_name = name;
    AttitudeSource source(cfg);
    const auto hit = source.lookup(base + 12 * kMs + 500'000);
    ASSERT_TRUE(hit.region_alive);
    ASSERT_EQ(hit.interp.status, InterpStatus::Ok);
    EXPECT_NEAR(hit.interp.yaw, 0.01 * 2.5, 1e-6);
    EXPECT_EQ(source.lookup(base - 1).interp.status, InterpStatus::TooOld);

    region.header.heartbeat_mono_ns.store(now_mono_ns() - 60 * kMs);
    EXPECT_FALSE(source.lookup(base + 12 * kMs).region_alive);
}

TEST(ShmConfig, ParseDefaultsAndValues)
{
    const auto d = parse_shm_link_config("");
    EXPECT_EQ(d.b2v_name, "/sentry_b2v");
    EXPECT_EQ(d.v2b_name, "/sentry_v2b");
    EXPECT_DOUBLE_EQ(d.max_extrapolation_s, 0.010);
    const auto c = parse_shm_link_config(
        R"({"b2v_name":"/x_b2v","attitude_time_offset_s":-0.004,"max_extrapolation_s":0.005})");
    EXPECT_EQ(c.b2v_name, "/x_b2v");
    EXPECT_EQ(c.v2b_name, "/sentry_v2b");
    EXPECT_DOUBLE_EQ(c.attitude_time_offset_s, -0.004);
    EXPECT_DOUBLE_EQ(c.max_extrapolation_s, 0.005);
    EXPECT_THROW(parse_shm_link_config(R"({"b2v_name":"nosl"})"), std::runtime_error);
    EXPECT_THROW(parse_shm_link_config(R"({"max_extrapolation_s":5.0})"), std::runtime_error);
}

TEST(ShmConfig, ShippedConfigParses)
{
    const auto cfg = load_shm_link_config(std::string(SHM_TEST_SOURCE_ROOT) +
                                          "/config/plugins/ShmLink.json");
    EXPECT_EQ(cfg.b2v_name, kDefaultB2vName);
    EXPECT_EQ(cfg.v2b_name, kDefaultV2bName);
}

TEST(ShmProtocolCopy, VersionAndLayoutPinned)
{
    EXPECT_EQ(kShmProtocolVersion, 1U);
    EXPECT_EQ(sizeof(B2vRegion), 4808U);
    EXPECT_EQ(sizeof(V2bRegion), 248U);
}
