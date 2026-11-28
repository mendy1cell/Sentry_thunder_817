#pragma once
// ============================================================================
// ThunderDetector — gen2 single-network front armor detector (plan task 5).
//
// Replaced the retired gen1 decode stack with the vendored NNdeployment lib
// (ArmorModel / Infantry-v8n): letterbox, BGR->RGB, normalize, NMS, enemy
// color filter and the white-armor 5-frame temporal filter ALL live inside
// the lib — this plugin only feeds frames, packs results and guards the
// class mapping.
//
// Identity class mapping (the core of gen2): the lib's class order
// {哨兵, 英雄, 工程, 3号步兵, 4号步兵, 5号步兵, 前哨站, 基地（底部）, 基地（顶部）}
// is index-identical to ArmorClass (SENTRY=0 .. BASE_BIG=8), so
// NNArmorInfo::num = NetArmorResult::armor_id is a DIRECT assignment — no
// runtime mapping table. Two guards lock that identity:
//   compile-time: static_assert(kLibClassOrderAligned) in ThunderDetector.cpp
//                 binds ArmorClass values to the lib indices (incl. the lib
//                 large-armor rule class 1|7 == NO1|BASE);
//   run-time:     packNetArmorResults verifies result.class_name against
//                 kLibClassNamesZh[armor_id]; a retrained/reordered lib table
//                 LOG(ERROR)s and the result is DROPPED — never silently
//                 re-labeled, never crashing the process.
//
// Output contract is byte-identical to the gen1 front detector:
// NNArmorInfo on kNnFront
// (end_points in FULL-sensor-frame coordinates — the hik camera publishes the
// hardware-ROI-cropped frame, so the ROI offsets are added back here exactly
// like gen1's packArmorInfos did).
//
// Initialization contract (src/app_plugin/README.md §1.2): declare() only
// parses/validates config (fail-fast); the ArmorModel is lazily constructed
// on the first process() inside try/catch with a 1 Hz non-blocking retry and
// GPU -> CPU fallback; nothing may escape process().
//
// Multi-instance contract (README §1.4): endpoint caches are instance member
// variables (never function-local statics) — RearThunderDetector (plan task
// 7) subclasses this and only swaps topics + config file.
// ============================================================================

#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include <foxglove/schemas.hpp>

#include "network_deployment_interface.hpp"  // NNdeployment: ArmorModel, NetArmorResult

#include "Detector.hpp"
#include "foxglove_viz/foxglove_viz.hpp"
#include "foxglove_viz/image_publisher.hpp"
#include "latest_buffer/latest_buffer.hpp"

// ============================================================================
// Pure packing seam (unit-tested by tests/thunder_detector_test.cpp — no
// model, no timing, fully deterministic).
// ============================================================================

namespace thunder
{

// The NNdeployment lib's armor-class name table, indexed by armor_id
// (network_postprocess.hpp:35 m_armor_names — VERIFIED index-identical to
// the ArmorClass enum). Byte-exact copy including full-width parentheses;
// the runtime guard in packNetArmorResults compares class_name against this
// table, so any drift between lib and this table drops results loudly.
inline constexpr std::array<const char *, 9> kLibClassNamesZh = {
    "哨兵", "英雄", "工程", "3号步兵", "4号步兵", "5号步兵", "前哨站", "基地（底部）", "基地（顶部）"};

// NetArmorResult (lib output, points in FED-IMAGE = camera-ROI-frame coords)
//   -> NNArmorInfo (framework contract, FULL-sensor-frame coords).
//
// Per result:
//   end_points : r.points direct copy (order already TL, BL, BR, TR — same as
//                gen1) + (roi_offset_x, roi_offset_y) ROI restore
//   size       : r.size direct copy (lib rule class 1|7 -> large == old
//                NO1|BASE isBigArmor; locked by static_assert in the .cpp)
//   num        : r.armor_id IDENTITY assignment (the gen2 fix — no table)
//   nn_color   : color_id 0->Blue, 1->Red, 2->White
//
// Drop policy (LOG(ERROR) + skip the result, never throw):
//   - armor_id outside [0, 9) or points.size() != 4  (malformed)
//   - class_name != kLibClassNamesZh[armor_id]        (lib table drift /
//                                                     retrained model swap)
//   - color_id not in {0, 1, 2}                       (purple is filtered
//                                                     inside the lib already)
// If `mismatch_dropped` is non-null it receives the number of dropped
// results (any drop category) — used by unit tests and telemetry.
[[nodiscard]] std::vector<NNArmorInfo> packNetArmorResults(
    const std::vector<NetArmorResult> & results, int roi_offset_x, int roi_offset_y,
    int * mismatch_dropped = nullptr);

// NetRuneResult (lib output, points in FED-IMAGE = camera-ROI-frame coords)
//   -> NNRuneInfo (framework contract, unchanged since gen1).
//
// The lib emits 5 keypoints in the order {top, left, R, right, bottom}
// (network_postprocess.cpp:923-933) and also as same-valued named members
// top/left/point_R/right/bottom. The downstream rune solver consumes them as
//   pts[0] = point_R, pts[1] = left, pts[2] = top, pts[3] = right, pts[4] = bottom
// (RmTrackerManager.cpp:170-175) — so the repack is a direct named-field copy
// (point_R, left, top, right, bottom), reproducing gen1 packRuneInfos's
// byte-identical output layout (nn_rune_detector.cpp:374-381).
//
//   class_id : carried verbatim. The NNRuneInfo field exists but has ZERO
//              downstream readers today (plan §已知保留问题 #3) — kept purely
//              for contract parity, never consumed here.
//
// No ROI restore: gen1's rune chain never applied the ROI offset (the rune
// solver consumes cropped-frame keypoints directly) — unlike the armor path.
// An empty input yields an empty output, which downstream reads as is_lost.
[[nodiscard]] std::vector<NNRuneInfo> packNetRuneResults(
    const std::vector<NetRuneResult> & results);

// ROI restore defaults for the FRONT camera: CameraManager.json drives the
// hik SDK hardware AOI (roi 1440x800 @ offset (0,112)) and publishes the
// CROPPED frame on image_front, while camera_info.yaml intrinsics describe
// the full 1440x1080 sensor — so keypoints must be shifted back into
// full-frame coordinates to stay PnP-correct, exactly like gen1
// (gen1 config roi_offset_y=112 -> ROI restore). Config keys
// roi_offset_x / roi_offset_y are OPTIONAL overrides; the rear-camera config
// (plan task 7) sets roi_offset_y=0.
inline constexpr int kDefaultRoiOffsetX = 0;
inline constexpr int kDefaultRoiOffsetY = 112;

// ECS enemy-color -> lib my-color translation. SEMANTIC-INVERSION BUG FIX:
// the two sides define the shared field OPPOSITELY, so a direct static_cast
// (the original ThunderDetector.cpp:420) INVERTED the lib's enemy-color filter.
//
//   ECS side (gen1 chain): MyColor carries the serial 0x5A detect_color =
//   ENEMY color (receive_decoder mapping.hpp to_my_color; RmReceiveDecoder.cpp
//   logs it as "detect_color"). gen1 packArmorInfos KEEPS the armors that
//   match it (pinned pre-retirement by the gen1 decode tests,
//   ColorFilterDropsMismatch) — so MyColor::Red=0 / Blue=1 (static_asserted
//   in ThunderDetector.cpp).
//
//   Lib side (NNdeployment): my_color = OUR color
//   (network_postprocess.cpp:184-186 — 1 <=> we are blue -> keep red,
//   0 <=> we are red -> keep blue).
//
// Enemy Blue (1) -> we are red  (0) -> lib keeps blue  ✓
// Enemy Red  (0) -> we are blue (1) -> lib keeps red   ✓
[[nodiscard]] inline int ecsEnemyColorToLibMyColor(MyColor enemy)
{
    return (enemy == MyColor::Blue) ? 0 : 1;
}

// One-frame delay line for the NNdeployment "async" infer mode.
//
// In async mode netProcess(frame N) SUBMITS frame N but RETURNS the result of
// frame N-1 (the first call returns the result of a gray start-up image).
// The detector must therefore publish that result together with frame N-1's
// own image / timestamp / ECS attitude, not with frame N's — otherwise the
// tracker's image-time attitude interpolation would be off by one frame.
//
// exchange(current): stores `current`, returns the frame stored by the previous
// call (nullopt on the very first call or right after reset(); in that case the
// result that came back belongs to nothing and must be discarded).
// reset(): forget the held frame (used when the armor model is bypassed, e.g.
// rune mode, so a stale in-flight result is never paired with a newer frame).
template <typename Frame>
class FrameDelay
{
public:
    [[nodiscard]] std::optional<Frame> exchange(Frame && current)
    {
        std::optional<Frame> previous = std::move(held_);
        held_ = std::move(current);
        return previous;
    }
    void reset() { held_.reset(); }
    [[nodiscard]] bool holding() const { return held_.has_value(); }

private:
    std::optional<Frame> held_;
};

}  // namespace thunder

// ============================================================================
// Plugin
// ============================================================================

class ThunderDetector : public Detector
{
public:
    ThunderDetector();

    void declare(app::Context & context) override;
    void process(const app::Context & context) override;

protected:
    // Subclass hooks (RearThunderDetector, plan task 7): identical core, only
    // topics + config file name swap. hasRuneBranch() is true for the FRONT
    // ThunderDetector (carries the plan task 8 rune branch); RearThunderDetector
    // overrides to false so its config/process skip rune entirely.
    explicit ThunderDetector(std::string config_name);
    [[nodiscard]] virtual const char * imageTopic() const;
    [[nodiscard]] virtual const char * nnTopic() const;
    [[nodiscard]] virtual const char * metricTopic() const;
    [[nodiscard]] virtual bool hasRuneBranch() const { return true; }

    // Lazy, rate-limited (1 Hz) model load with GPU -> CPU fallback (mirrors
    // gen1 ensureModelLoaded). Returns true when the model is ready.
    [[nodiscard]] bool ensureModelLoaded();
    // Rune model (Rune-v8n) lazy load — same retry/fallback contract.
    [[nodiscard]] bool ensureRuneModelLoaded();

    // --- config (declare-time, fail-fast) ---
    std::string config_name_;
    std::filesystem::path model_path_;
    std::string device_;
    // Optional config key "infer_mode": "sync" (default, unchanged behaviour) or
    // "async" (2-slot pipeline: inference of frame N overlaps CPU work of frame
    // N+1, at the cost of publishing each result one frame later).
    std::string infer_mode_ = "sync";
    float confidence_threshold_ = 0.5f;
    int roi_offset_x_ = thunder::kDefaultRoiOffsetX;
    int roi_offset_y_ = thunder::kDefaultRoiOffsetY;

    // --- rune config (plan task 8; front-only — RearThunderDetector overrides
    // hasRuneBranch() so its config carries no rune keys) ---
    std::filesystem::path rune_model_path_;
    std::string rune_device_ = "GPU";
    float rune_confidence_threshold_ = 0.5f;

    // --- runtime state ---
    std::unique_ptr<ArmorModel> model_;
    // True only if model_ was actually built in async mode (a CPU fallback is
    // always sync, so this can differ from infer_mode_).
    bool async_active_{false};
    thunder::FrameDelay<InputFrame> frame_delay_;  // used only while async_active_
    std::chrono::steady_clock::time_point last_load_attempt_{};
    bool load_pending_{true};
    std::uint64_t process_cycles_{0};
    cv::Mat bgr_buffer_;  // RGB->BGR 转换复用缓冲（~4.5MB/帧，消除每帧 mmap 分配抖动）

    std::unique_ptr<RuneModel> rune_model_;
    std::chrono::steady_clock::time_point last_rune_load_attempt_{};
    bool rune_load_pending_{true};
    std::uint64_t rune_cycles_{0};

    // --- endpoint cache (member vars, README §1.4 multi-instance rule) ---
    std::optional<LatestBuffer<InputFrame>::Subscriber> input_;
    std::optional<LatestBuffer<InputFrameWithNNResults>::Publisher> output_;

    // --- foxglove telemetry (A/B capture parity with gen1, plan 5f) ---
    // latency/det-count metrics publisher (created once, cached; topic is
    // per-camera via metricTopic()) and the throttled (~15 Hz) JPEG
    // detection-box stream. Both are gated by the ("detector", ...) module
    // switches in config/visualize.json (hot-reloaded); the image stream
    // publishes through foxglove_viz::ImagePublisher.
    foxglove_viz::DataPublisher<double, int64_t>::Ptr det_metric_pub_;
    foxglove_viz::ImagePublisher::Ptr image_pub_;
    std::chrono::steady_clock::time_point last_image_viz_{};
};

// Rear armor detector plugin (plan task 7): identical gen2 core, wired to
// image_rear -> nn_rear via the inherited virtual hooks, with the rear config
// (RearThunderDetector.json) carrying roi_offset_y=0 so ROI restore stays
// correct for the rear camera's full-sensor frame. Armor-only — the rune
// branch is a front concern; hasRuneBranch() stays false (inherited default).
// Mirrors the gen1 rear subclass pattern (a 22-line front-detector subclass).
class RearThunderDetector : public ThunderDetector
{
public:
    RearThunderDetector();

protected:
    [[nodiscard]] const char * imageTopic() const override;
    [[nodiscard]] const char * nnTopic() const override;
    [[nodiscard]] const char * metricTopic() const override;
    [[nodiscard]] bool hasRuneBranch() const override { return false; }
};
