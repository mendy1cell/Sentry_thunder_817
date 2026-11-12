#pragma once

// ============================================================================
// Front / rear Hik camera plugins (migration task T4,
// .omo/plans/rm-vision-to-autoaim-frame.md).
//
// Both plugins share one capture contract (G11):
//   * acquisition is FREE-RUNNING and SDK-frame-driven — process() blocks
//     exactly once, inside HikCamera::getFrame()/MV_CC_GetImageBuffer. It is
//     NEVER gated on the ECS channel (the placeholder SingleCameraManager's
//     wait_next gating pattern must not be reproduced);
//   * per frame, the latest ECSData is snapshotted non-blocking via
//     LatestChannel::Subscriber::try_get_new() and copied into
//     InputFrame.ecs_data (a default-constructed snapshot is used until the
//     first 0x5A arrives);
//   * InputFrame.timestamp = frame receipt time (timetool::now(), same clock
//     base as ECSData.timestamp);
//   * exposure/gain hot tuning: 1 Hz JSON mtime check (ReJson semantics)
//     re-reads config/plugins/<name>.json and applies changed values;
//   * device loss: 1 Hz rate-limited WARN + non-blocking reopen state machine
//     (G8) — process() always returns, no exception escapes it.
//
// Topics are COMPILE-TIME constants from plugin_topics.hpp (G6: a wrong
// wiring must fail at build time; config files must never drive topics).
//
// Endpoint caches are instance members, not function statics — front/rear are
// distinct subclasses instantiated once each (src/app_plugin/README.md §1.4).
// ============================================================================

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "CameraManager.hpp"
#include "hik_camera.hpp"
#include "plugin_topics.hpp"

namespace app_plugin
{

class HikCameraManagerBase : public CameraManager
{
public:
    ~HikCameraManagerBase() override;

    void process(const app::Context &context) final;

protected:
    // `register_name` doubles as the config file stem
    // (config/plugins/<register_name>.json) and the log tag.
    HikCameraManagerBase(std::string register_name, const char *image_topic);

    void declare(app::Context &context) override;

private:
    // 1 Hz housekeeping: capture fps observability (replaces the ROS
    // /camera_fps topic) + exposure/gain hot reload on JSON mtime change.
    void tickOneHz();

    const std::string register_name_;
    const char *image_topic_; // plugin_topics::kImageFront / kImageRear

    std::optional<LatestChannel<ECSData>::Subscriber> ecs_sub_;
    std::optional<LatestBuffer<InputFrame>::Publisher> frame_pub_;

    std::unique_ptr<HikCamera> camera_;
    ECSData last_ecs_{}; // latest snapshot; default-constructed until first 0x5A

    // 1 Hz pacing / hot-reload bookkeeping.
    std::string config_path_;
    std::chrono::steady_clock::time_point last_open_attempt_{};
    timetool::Timestamp last_tick_{};
    std::time_t config_mtime_ = 0;
    std::uint64_t frame_count_ = 0;
};

// Front camera — REGISTER name "CameraManager" is kept from the placeholder
// so config/runtime_config.json keeps working (front == the default chain).
class FrontCameraManager final : public HikCameraManagerBase
{
public:
    FrontCameraManager() : HikCameraManagerBase("CameraManager", plugin_topics::kImageFront) {}
};

// Rear camera — its own registration name and its own image topic so the
// front/rear LatestBuffers can never merge (G1/G6).
class RearCameraManager final : public HikCameraManagerBase
{
public:
    RearCameraManager() : HikCameraManagerBase("RearCameraManager", plugin_topics::kImageRear) {}
};

} // namespace app_plugin
