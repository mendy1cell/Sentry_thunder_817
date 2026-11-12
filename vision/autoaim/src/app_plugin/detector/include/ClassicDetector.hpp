#pragma once

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "Detector.hpp"
#include "latest_buffer/latest_buffer.hpp"

#include "classic_detector.hpp"

// Classic OpenCV armor detector plugin (migration plan T10): light-bar
// threshold + geometry pairing + mlp.onnx number classification + PCA corner
// refinement, ported from the rm_vision_ws "armor_detector" package.
//
// ASSEMBLY RULE (mutual exclusion): declares EXACTLY the same topics as
// ThunderDetector — input kImageFront, output kNnFront — so the two front detectors
// are config-swappable alternatives. They must NEVER appear in the same
// runtime_config.json plugin list: both would declare input on image_front and
// Context's network validation rejects a second LatestBuffer consumer
// ("LatestBuffer can have at most one consumer") at startup. Swap, don't stack.
//
// Init/config contract mirrors ThunderDetector exactly (src/app_plugin/README.md):
// config/plugins/ClassicDetector.json parsed and validated in declare()
// (fail-fast, executable-relative paths); the classifier model is loaded on
// the first process() with a 1 Hz non-blocking retry (G8); nothing may escape
// process().
class ClassicDetector : public Detector
{
public:
    ClassicDetector() = default;

    void declare(app::Context & context) override;
    void process(const app::Context & context) override;

private:
    // Lazy, rate-limited (1 Hz) core construction (model load included).
    // Returns true when the classic detector core is ready.
    [[nodiscard]] bool ensureCoreLoaded();

    // --- config (declare-time, fail-fast) ---
    int binary_thres_ = 80;
    rm_auto_aim::Detector::LightParams light_params_{};
    rm_auto_aim::Detector::ArmorParams armor_params_{};
    double classifier_threshold_ = 0.8;
    std::vector<std::string> ignore_classes_;
    bool use_pca_ = true;
    std::filesystem::path model_path_;
    std::filesystem::path label_path_;
    std::filesystem::path camera_info_path_;

    // --- runtime state ---
    std::unique_ptr<rm_auto_aim::Detector> core_;
    std::chrono::steady_clock::time_point last_load_attempt_{};
    bool load_pending_{true};
    std::uint64_t process_cycles_{0};

    // --- endpoint cache (member vars, README §3.3) ---
    std::optional<LatestBuffer<InputFrame>::Subscriber> input_;
    std::optional<LatestBuffer<InputFrameWithNNResults>::Publisher> output_;
};
