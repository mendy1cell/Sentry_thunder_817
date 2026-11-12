// Two-process stress test of the shm link (nav-vision-refactor-plan 4.3).
//
// Child  = bridge simulator: creates /b2v and /v2b (new objects every start, new
//          epoch), writes the attitude ring with EVERY field derived from one
//          counter, beats the header, and verifies every v2b command / selected
//          target it reads (all 12 floats and the doubles == the counter).
// Parent = vision: ReceiveCore on b2v (checks every event is internally
//          consistent), SendCore on v2b writing counter-filled commands.
// The child is SIGKILLed and restarted every ~2.5 s: the parent must detect
// the dead heartbeat / recreated object, emit tracker resets and recover.
// Duration: SHM_STRESS_SECONDS (default 10).
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <thread>

#include <signal.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#include "shm_link/receive_core.hpp"
#include "shm_link/send_core.hpp"
#include "shm_link/shm_map.hpp"

using namespace shm_link;
using namespace sentry_shm;

namespace
{
struct SharedCounters  // anonymous shared mapping: survives the SIGKILLed child
{
    std::atomic<std::uint64_t> child_cmd_checked;
    std::atomic<std::uint64_t> child_cmd_bad;
    std::atomic<std::uint64_t> child_sel_checked;
    std::atomic<std::uint64_t> child_sel_bad;
    std::atomic<std::uint64_t> child_starts;
};

template <class F>
bool all_equal(const float *f, std::size_t n, F expect)
{
    for (std::size_t i = 0; i < n; ++i)
        if (f[i] != expect)
            return false;
    return true;
}

[[noreturn]] void bridge_child(const std::string &b2v_name, const std::string &v2b_name,
                               SharedCounters *shared)
{
    std::string err;
    auto b2v_map = ShmMap::create(b2v_name, sizeof(B2vRegion), err);
    auto v2b_map = ShmMap::create(v2b_name, sizeof(V2bRegion), err);
    if (!b2v_map || !v2b_map)
        _exit(2);
    auto &b2v = *static_cast<B2vRegion *>(b2v_map->data());
    auto &v2b = *static_cast<V2bRegion *>(v2b_map->data());
    header_init(b2v.header, kMagicB2v, sizeof(B2vRegion));
    header_init(v2b.header, kMagicV2b, sizeof(V2bRegion));
    header_begin_session(b2v.header, static_cast<std::uint32_t>(::getpid()), make_epoch());
    shared->child_starts.fetch_add(1);

    std::uint64_t c = 0, last_cmd = 0, last_sel = 0;
    for (;;)
    {
        ++c;
        AttitudeSample s{};
        const auto v = static_cast<float>(c);
        s.rx_mono_ns = now_mono_ns();
        s.rx_real_ns = c;  // counter doubles as the timestamp
        s.roll = s.pitch = s.yaw = v;
        s.gimbal_roll = s.gimbal_pitch = s.small_yaw_abs = s.big_yaw_abs = s.small_yaw_rel = v;
        s.flags = kAttFlagHaveVision | kAttFlagHaveGimbal;
        s.source = (c % 2 == 0) ? 0x5AU : 0x5EU;
        ring_push(b2v.ring, s);
        header_beat(b2v.header);

        RefereeSnapshot r{};
        r.update_id = c;
        r.valid_mask = kRefValidHp;
        for (auto &hp : r.robot_hp)
            hp = static_cast<std::uint16_t>(c & 0xFFFF);
        seqlock_write(b2v.referee, r);

        V2bCommand cmd;
        if (seqlock_read(v2b.cmd, cmd) && cmd.cmd_id != 0 && cmd.cmd_id != last_cmd)
        {
            last_cmd = cmd.cmd_id;
            const bool bits_ok =
                cmd.kind == kCmdKindVision &&
                cmd.bits == pack_vision_bits((cmd.cmd_id & 1) != 0, ((cmd.cmd_id >> 1) & 1) != 0,
                                             static_cast<std::uint8_t>((cmd.cmd_id >> 2) & 7),
                                             static_cast<std::uint8_t>((cmd.cmd_id >> 5) & 7));
            shared->child_cmd_checked.fetch_add(1);
            if (!bits_ok || !all_equal(cmd.f, 12, static_cast<float>(cmd.cmd_id)) ||
                cmd.stamp_mono_ns != cmd.cmd_id)
                shared->child_cmd_bad.fetch_add(1);
        }
        SelectedTargetShm sel;
        if (seqlock_read(v2b.selected, sel) && sel.update_id != 0 && sel.update_id != last_sel)
        {
            last_sel = sel.update_id;
            const double d = static_cast<double>(sel.update_id);
            shared->child_sel_checked.fetch_add(1);
            if (!all_equal(sel.state, 12, static_cast<float>(sel.update_id)) || sel.yaw != d ||
                sel.pitch != d || sel.roll != d || sel.stamp_mono_ns != sel.update_id)
                shared->child_sel_bad.fetch_add(1);
        }
        std::this_thread::sleep_for(std::chrono::microseconds(300));
    }
}

pid_t spawn_child(const std::string &b2v, const std::string &v2b, SharedCounters *shared)
{
    const pid_t pid = ::fork();
    if (pid == 0)
        bridge_child(b2v, v2b, shared);
    return pid;
}
}  // namespace

TEST(ShmStress, TwoProcessKillRestartWriter)
{
    int seconds = 10;
    if (const char *env = std::getenv("SHM_STRESS_SECONDS"))
        seconds = std::max(2, std::atoi(env));

    auto *shared = static_cast<SharedCounters *>(::mmap(
        nullptr, sizeof(SharedCounters), PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0));
    ASSERT_NE(shared, MAP_FAILED);
    std::memset(static_cast<void *>(shared), 0, sizeof(SharedCounters));

    const std::string b2v_name = "/autoaim_stress_b2v_" + std::to_string(::getpid());
    const std::string v2b_name = "/autoaim_stress_v2b_" + std::to_string(::getpid());

    pid_t child = spawn_child(b2v_name, v2b_name, shared);
    ASSERT_GT(child, 0);

    std::unique_ptr<ShmMap> b2v_map, v2b_map;
    ReceiveCore rx;
    std::optional<SendCore> tx;
    ReceiveEvents ev;
    std::string err;

    std::uint64_t ecs_checked = 0, ecs_bad = 0, gimbal_checked = 0, gimbal_bad = 0;
    std::uint64_t referee_checked = 0, referee_bad = 0, vision_cmds = 0;
    std::uint64_t kills = 0, stale_seen = 0, live_after_restart = 0;
    std::uint64_t n = 0;
    bool live_since_start = false;
    auto last_current = std::chrono::steady_clock::now();
    auto last_kill = std::chrono::steady_clock::now();
    const auto end = last_kill + std::chrono::seconds(seconds);
    bool child_dead = false;
    auto restart_at = std::chrono::steady_clock::time_point{};

    while (std::chrono::steady_clock::now() < end)
    {
        const auto now = std::chrono::steady_clock::now();

        // ---- writer kill / restart ----
        if (!child_dead && now - last_kill >= std::chrono::milliseconds(2500))
        {
            ASSERT_TRUE(live_since_start) << "reader never saw the writer live before kill";
            ::kill(child, SIGKILL);
            ::waitpid(child, nullptr, 0);
            child_dead = true;
            ++kills;
            restart_at = now + std::chrono::milliseconds(120);  // > 50 ms heartbeat timeout
            live_since_start = false;
        }
        if (child_dead && now >= restart_at)
        {
            child = spawn_child(b2v_name, v2b_name, shared);
            ASSERT_GT(child, 0);
            child_dead = false;
            last_kill = now;
        }

        // ---- attach / re-attach (also when the object was recreated) ----
        if (now - last_current >= std::chrono::milliseconds(20))
        {
            last_current = now;
            if (b2v_map && !b2v_map->still_current())
            {
                rx.detach(ev);
                b2v_map.reset();
            }
            if (v2b_map && !v2b_map->still_current())
            {
                tx.reset();
                v2b_map.reset();
            }
            if (!b2v_map)
            {
                b2v_map = attach_region<B2vRegion>(b2v_name, kMagicB2v, false, err);
                if (b2v_map)
                    rx.set_region(region_of<B2vRegion>(b2v_map));
            }
            if (!v2b_map)
            {
                v2b_map = attach_region<V2bRegion>(v2b_name, kMagicV2b, true, err);
                if (v2b_map)
                {
                    tx.emplace(region_of<V2bRegion>(v2b_map));
                    tx->begin_session(static_cast<std::uint32_t>(::getpid()), make_epoch());
                }
            }
        }

        // ---- vision -> bridge: counter-filled command + selected target ----
        if (tx)
        {
            tx->beat();
            // The child expects cmd_id == counter; SendCore counts from 1 per session
            // (a restart creates a new SendCore), so derive the counter from it.
            n = tx->commands_written() + 1;
            FireResult fire{};
            fire.mode = AimMode::AutoAim;
            fire.target.tracking = (n & 1) != 0;
            fire.target.allow_fire = ((n >> 1) & 1) != 0;
            fire.target.id = static_cast<std::uint8_t>((n >> 2) & 7);
            fire.target.armors_num = static_cast<std::uint8_t>((n >> 5) & 7);
            for (auto &x : fire.target.state)
                x = static_cast<float>(n);
            ECSData ecs{};
            ecs.yaw = ecs.pitch = ecs.roll = static_cast<double>(n);
            tx->write_fire(fire, &ecs, n);  // stamp == counter (checked by the child)
            ++vision_cmds;
        }

        // ---- bridge -> vision ----
        if (b2v_map)
        {
            ev.clear();
            const auto state = rx.poll(now_mono_ns(), true, ev);
            if (state == ReceiveCore::State::Live)
            {
                live_since_start = true;
                if (kills > 0)
                    ++live_after_restart;
            }
            else if (state == ReceiveCore::State::Stale)
                ++stale_seen;
            for (const auto &e : ev.ecs)
            {
                ++ecs_checked;
                const auto t = static_cast<double>(e.timestamp.time_since_epoch().count());
                if (!(e.yaw == e.pitch && e.pitch == e.roll && e.yaw == t &&
                      e.yaw == std::floor(e.yaw) && static_cast<std::uint64_t>(e.yaw) % 2 == 0))
                    ++ecs_bad;
            }
            for (const auto &g : ev.gimbal)
            {
                ++gimbal_checked;
                if (!(g.roll == g.pitch && g.pitch == g.small_yaw_abs && g.small_yaw_abs == g.big_yaw_abs &&
                      g.big_yaw_abs == g.small_yaw_rel && g.roll == std::floor(g.roll) &&
                      static_cast<std::uint64_t>(g.roll) % 2 == 1))
                    ++gimbal_bad;
            }
            if (ev.referee)
            {
                ++referee_checked;
                const auto &r = *ev.referee;
                if (!(r.red_1_robot_hp == r.red_base_hp && r.red_base_hp == r.blue_1_robot_hp &&
                      r.blue_1_robot_hp == r.blue_base_hp))
                    ++referee_bad;
            }
        }
        std::this_thread::sleep_for(std::chrono::microseconds(500));
    }

    if (!child_dead)
    {
        ::kill(child, SIGKILL);
        ::waitpid(child, nullptr, 0);
    }
    ::shm_unlink(b2v_name.c_str());
    ::shm_unlink(v2b_name.c_str());

    std::printf("[stress] %ds: kills=%llu child_starts=%llu ecs=%llu gimbal=%llu referee=%llu "
                "cmds=%llu child_cmd_checked=%llu child_sel_checked=%llu resets=%llu stale_polls=%llu\n",
                seconds, (unsigned long long)kills, (unsigned long long)shared->child_starts.load(),
                (unsigned long long)ecs_checked, (unsigned long long)gimbal_checked,
                (unsigned long long)referee_checked, (unsigned long long)vision_cmds,
                (unsigned long long)shared->child_cmd_checked.load(),
                (unsigned long long)shared->child_sel_checked.load(),
                (unsigned long long)rx.resets_emitted(), (unsigned long long)stale_seen);

    EXPECT_GE(kills, 2U);
    EXPECT_EQ(shared->child_starts.load(), kills + 1);
    EXPECT_GT(ecs_checked, 500U);
    EXPECT_GT(gimbal_checked, 500U);
    EXPECT_GT(referee_checked, 100U);
    EXPECT_EQ(ecs_bad, 0U);
    EXPECT_EQ(gimbal_bad, 0U);
    EXPECT_EQ(referee_bad, 0U);
    EXPECT_GT(shared->child_cmd_checked.load(), 500U);
    EXPECT_GT(shared->child_sel_checked.load(), 500U);
    EXPECT_EQ(shared->child_cmd_bad.load(), 0U);
    EXPECT_EQ(shared->child_sel_bad.load(), 0U);
    // every kill must have produced at least one tracker reset, and the link must recover
    EXPECT_GE(rx.resets_emitted(), kills);
    EXPECT_GT(live_after_restart, 100U);
    ::munmap(shared, sizeof(SharedCounters));
}
