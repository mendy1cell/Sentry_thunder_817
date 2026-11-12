#include "SingleCameraManager.hpp"

#include <chrono>
#include <cstdint>
#include <thread>

#include <glog/logging.h>
#include <opencv2/core.hpp>

#include "class_loader.hpp"
#include "plugin_topics.hpp"
#include "time/time.hpp"

namespace app_plugin
{

// Synthetic frame geometry mirrors the front Hik camera ROI
// (config/plugins/CameraManager.json: 0,112 1440x800) so ThunderDetector's
// letterbox/ROI-restore path exercises the same shapes as on-robot.
namespace
{
constexpr int kSyntheticWidth = 1440;
constexpr int kSyntheticHeight = 800;
} // namespace

void SingleCameraManager::declare(app::Context &context)
{
    // Named topics (topic ledger, G6): consume the ECS channel published by
    // ReceiveDecoder, produce the FRONT image buffer consumed by ThunderDetector.
    // Replaces the base class default (empty-topic) declarations — the
    // placeholder's own override precedent.
    context.declare_input_channel<ECSData>(this, plugin_topics::kEcs);
    context.declare_output_buffer<InputFrame>(this, plugin_topics::kImageFront);

    LOG(INFO) << "[DebugCameraSource] declare OK: " << plugin_topics::kEcs
              << " -> " << plugin_topics::kImageFront
              << " synthetic " << kSyntheticWidth << "x" << kSyntheticHeight
              << " BGR (debug_sim only, never in production list)";
}

void SingleCameraManager::process(const app::Context &context)
{
    static std::uint64_t cycles = 0;
    ++cycles;
    if (cycles == 1 || cycles % 100 == 0)
        LOG(INFO) << "[DebugCameraSource] running, cycles=" << cycles;

    // Endpoint caches (single instance — function static is fine per
    // src/app_plugin/README.md §1.4).
    static auto input = context.get_channel_subscriber<ECSData>(this, plugin_topics::kEcs);
    static auto output = context.get_buffer_publisher<InputFrame>(this, plugin_topics::kImageFront);

    // Placeholder synthetic-frame logic, kept: one frame per ECS message.
    // The single blocking wait per round (G13) is this wait_next.
    const auto ecs_data = input.wait_next();

    // A valid (all-black) image is required: an empty cv::Mat would make
    // ThunderDetector's netProcess on resize, stalling the whole chain and
    // starving SendEncoder. Black frames decode to zero armors — exactly the
    // no-target path the debug chain must still push through to 0xA5.
    static const cv::Mat synthetic_frame(
        kSyntheticHeight, kSyntheticWidth, CV_8UC3, cv::Scalar::all(0));

    InputFrame frame;
    frame.ecs_data = *ecs_data;
    frame.timestamp = timetool::now();
    frame.img = synthetic_frame; // shallow, read-only share
    output.push(std::move(frame));
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
}

} // namespace app_plugin

REGISTER_PLUGIN("DebugCameraSource", app_plugin::SingleCameraManager)
