// ShmReceiveDecoder —— 共享内存接收（Sentry hardware_bridge 独占串口时使用）。
// 任务 4.3；协议见 common/sentry_hardware_bridge/include/sentry_hardware_bridge/shm_protocol.hpp，解码逻辑见
// shm_link/receive_core.cpp（复用 receive_decoder/mapping.hpp 的映射函数）。

#include "receive_decoder/ShmReceiveDecoder.hpp"

#include <thread>

#include "class_loader.hpp"
#include "switch_config/switch_config.hpp"

namespace app_plugin
{
namespace
{
const char *state_name(shm_link::ReceiveCore::State s)
{
    switch (s)
    {
        case shm_link::ReceiveCore::State::NoRegion: return "no-region";
        case shm_link::ReceiveCore::State::Stale: return "STALE";
        case shm_link::ReceiveCore::State::Live: return "live";
    }
    return "?";
}
}  // namespace

void ShmReceiveDecoder::declare(app::Context &context)
{
    context.declare_output_channel<ECSData>(this, plugin_topics::kEcs);
    context.declare_output_channel<ControlSignal>(this, plugin_topics::kControl);
    context.declare_output_channel<RefereeData>(this, plugin_topics::kReferee);
    context.declare_output_channel<GimbalState>(this, plugin_topics::kGimbalState);

    config_ = shm_link::load_shm_link_config(shm_link::default_shm_link_config_path());
    // TrackerManager switches to image-time attitude interpolation when it sees this.
    shm_link::mark_shm_decoder_active();
    LOG(INFO) << "[ShmReceiveDecoder] config ok: b2v='" << config_.b2v_name
              << "' attitude_time_offset_s=" << config_.attitude_time_offset_s
              << " max_extrapolation_s=" << config_.max_extrapolation_s;
}

void ShmReceiveDecoder::ensure_attached()
{
    const auto now = std::chrono::steady_clock::now();
    if (map_ && now - last_current_check_ >= std::chrono::milliseconds(500))
    {
        last_current_check_ = now;
        if (!map_->still_current())
        {
            LOG(WARNING) << "[ShmReceiveDecoder] " << config_.b2v_name
                         << " was recreated (bridge restart), re-attaching";
            core_.detach(events_);
            map_.reset();
            last_attach_try_ = {};
        }
    }
    if (map_)
        return;
    if (last_attach_try_ != std::chrono::steady_clock::time_point{} &&
        now - last_attach_try_ < std::chrono::duration<double>(config_.attach_retry_s))
        return;
    last_attach_try_ = now;
    std::string error;
    map_ = shm_link::attach_region<sentry_shm::B2vRegion>(config_.b2v_name, sentry_shm::kMagicB2v,
                                                          false, error);
    if (!map_)
    {
        LOG(WARNING) << "[ShmReceiveDecoder] attach " << config_.b2v_name << " failed: " << error
                     << " (retrying every " << config_.attach_retry_s << " s)";
        return;
    }
    last_current_check_ = now;
    core_.set_region(shm_link::region_of<sentry_shm::B2vRegion>(map_));
    LOG(INFO) << "[ShmReceiveDecoder] attached " << config_.b2v_name;
}

void ShmReceiveDecoder::process(const app::Context &context)
{
    try
    {
        if (!ecs_pub_)
        {
            ecs_pub_.emplace(context.get_channel_publisher<ECSData>(this, plugin_topics::kEcs));
            control_pub_.emplace(context.get_channel_publisher<ControlSignal>(this, plugin_topics::kControl));
            referee_pub_.emplace(context.get_channel_publisher<RefereeData>(this, plugin_topics::kReferee));
            gimbal_pub_.emplace(context.get_channel_publisher<GimbalState>(this, plugin_topics::kGimbalState));
        }

        events_.clear();
        ensure_attached();
        const auto now = std::chrono::steady_clock::now();
        if (!map_)
        {
            for (const auto &signal : events_.control)  // reset from a vanished bridge
                control_pub_->publish(std::make_shared<const ControlSignal>(signal));
            referee_viz_.resetSession();
            referee_viz_.tick(now, false);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            return;
        }

        const auto state = core_.poll(sentry_shm::now_mono_ns(),
                                      switch_cfg::switch_enabled("referee", "enable"), events_);
        if (state != last_state_)
        {
            LOG(INFO) << "[ShmReceiveDecoder] bridge link " << state_name(last_state_) << " -> "
                      << state_name(state) << " (epoch=" << core_.epoch() << ")";
            if (state != shm_link::ReceiveCore::State::Live)
                referee_viz_.resetSession();
            last_state_ = state;
        }

        for (const auto &ecs : events_.ecs)
        {
            ecs_pub_->publish(std::make_shared<const ECSData>(ecs));
            referee_viz_.onEnemyColor(ecs.enemy_color);
        }
        for (const auto &signal : events_.control)
            control_pub_->publish(std::make_shared<const ControlSignal>(signal));
        for (const auto &gimbal : events_.gimbal)
            gimbal_pub_->publish(std::make_shared<const GimbalState>(gimbal));
        if (events_.referee)
        {
            referee_pub_->publish(std::make_shared<const RefereeData>(*events_.referee));
            referee_viz_.onReferee(*events_.referee, now);
        }

        referee_viz_.tick(now, state == shm_link::ReceiveCore::State::Live);

        if (now - last_summary_log_ >= std::chrono::seconds(1))
        {
            last_summary_log_ = now;
            LOG(INFO) << "[ShmReceiveDecoder] state=" << state_name(state)
                      << " samples=" << core_.samples_decoded()
                      << " resets=" << core_.resets_emitted();
        }

        // Bare scheduler loop: the bridge pushes samples at ~200 Hz, 1 ms polling is plenty.
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    catch (const std::exception &e)
    {
        LOG(WARNING) << "[ShmReceiveDecoder] exception in process() (suppressed): " << e.what();
    }
    catch (...)
    {
        LOG(WARNING) << "[ShmReceiveDecoder] unknown exception in process() (suppressed)";
    }
}

}  // namespace app_plugin

REGISTER_PLUGIN("ShmReceiveDecoder", app_plugin::ShmReceiveDecoder)
