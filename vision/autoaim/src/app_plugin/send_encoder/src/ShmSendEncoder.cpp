// ShmSendEncoder —— 共享内存发送（任务 4.3）。不做串口 I/O，不写 0xA4/0xA3。

#include "ShmSendEncoder.hpp"

#include <stdexcept>

#include <glog/logging.h>
#include <unistd.h>

#include "class_loader.hpp"
#include "switch_config/switch_config.hpp"

namespace app_plugin
{

ShmSendEncoder::~ShmSendEncoder()
{
    stop_.store(true);
    if (heartbeat_thread_.joinable())
        heartbeat_thread_.join();
}

void ShmSendEncoder::declare(app::Context &context)
{
    context.declare_input_buffer<FireResult>(this, plugin_topics::kFire);
    context.declare_input_channel<ECSData>(this, plugin_topics::kEcs);  // selected-target summary
    // Deliberately no chassis command input.

    // The bridge encodes 0xA5 with the sentry byte1 layout only.
    if (switch_cfg::dialect() != switch_cfg::Dialect::Sentry)
        throw std::runtime_error("[ShmSendEncoder] config/switches.json dialect must be 'sentry' "
                                 "(hardware_bridge only encodes the sentry 0xA5 layout)");
    config_ = shm_link::load_shm_link_config(shm_link::default_shm_link_config_path());
    LOG(INFO) << "[ShmSendEncoder] config ok: v2b='" << config_.v2b_name
              << "' heartbeat_period_s=" << config_.heartbeat_period_s
              << " (no serial I/O, no 0xA4/0xA3)";
}

void ShmSendEncoder::ensure_attached()
{
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(region_mutex_);
    if (map_ && now - last_current_check_ >= std::chrono::milliseconds(500))
    {
        last_current_check_ = now;
        if (!map_->still_current())
        {
            LOG(WARNING) << "[ShmSendEncoder] " << config_.v2b_name
                         << " was recreated (bridge restart), re-attaching";
            core_.reset();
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
    map_ = shm_link::attach_region<sentry_shm::V2bRegion>(config_.v2b_name, sentry_shm::kMagicV2b,
                                                          true, error);
    if (!map_)
    {
        LOG(WARNING) << "[ShmSendEncoder] attach " << config_.v2b_name << " failed: " << error
                     << " (retrying every " << config_.attach_retry_s << " s)";
        return;
    }
    last_current_check_ = now;
    core_.emplace(shm_link::region_of<sentry_shm::V2bRegion>(map_));
    core_->begin_session(static_cast<std::uint32_t>(::getpid()), shm_link::make_epoch());
    LOG(INFO) << "[ShmSendEncoder] attached " << config_.v2b_name << ", new session";
    if (!heartbeat_thread_.joinable())
        heartbeat_thread_ = std::thread([this] { heartbeat_loop(); });
}

void ShmSendEncoder::heartbeat_loop()
{
    const auto period = std::chrono::duration<double>(config_.heartbeat_period_s);
    while (!stop_.load())
    {
        {
            std::lock_guard<std::mutex> lock(region_mutex_);
            if (core_)
                core_->beat();
        }
        std::this_thread::sleep_for(period);
    }
}

void ShmSendEncoder::process(const app::Context &context)
{
    try
    {
        if (!fire_input_)
        {
            fire_input_ = std::make_unique<::LatestBuffer<FireResult>::Subscriber>(
                context.get_buffer_subscriber<FireResult>(this, plugin_topics::kFire));
            ecs_sub_.emplace(context.get_channel_subscriber<ECSData>(this, plugin_topics::kEcs));
        }
        ensure_attached();

        if (const auto ecs = ecs_sub_->try_get_new())
            last_ecs_ = *ecs;

        // Non-blocking, same as SendEncoderPlugin (PlannerControl owns the blocking point).
        if (const auto fire = fire_input_->try_pop())
        {
            std::lock_guard<std::mutex> lock(region_mutex_);
            if (core_)
            {
                const std::uint64_t id = core_->write_fire(
                    *fire, last_ecs_ ? &*last_ecs_ : nullptr, sentry_shm::now_mono_ns());
                id != 0 ? ++commands_ : ++skipped_;
            }
        }

        const auto now = std::chrono::steady_clock::now();
        if (now - last_stats_log_ >= std::chrono::seconds(1))
        {
            last_stats_log_ = now;
            LOG(INFO) << "[ShmSendEncoder] commands=" << commands_ << " skipped(no rune target)="
                      << skipped_ << " attached=" << (map_ ? 1 : 0);
        }
    }
    catch (const std::exception &e)
    {
        LOG(ERROR) << "[ShmSendEncoder] process error: " << e.what();
    }
    catch (...)
    {
        LOG(ERROR) << "[ShmSendEncoder] process error: unknown exception";
    }
}

}  // namespace app_plugin

REGISTER_PLUGIN("ShmSendEncoder", app_plugin::ShmSendEncoder)
