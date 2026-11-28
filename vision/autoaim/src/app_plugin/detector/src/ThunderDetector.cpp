#include "ThunderDetector.hpp"

#include <stdexcept>
#include <utility>

#include <glog/logging.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "class_loader.hpp"
#include "common/camera_info.hpp"
#include "common/json.hpp"
#include "common/paths.hpp"
#include "common/roi_guard.hpp"
#include "foxglove_viz/viz_config.hpp"
#include "json/ReJson.hpp"
#include "plugin_topics.hpp"

#include "rune/rune_mode.hpp"
#include "type/ArmorClass.hpp"

namespace
{

// --- compile-time identity lock (plan task 1d, enforced in this TU) --------
//
// The lib's documented class order {哨兵, 英雄, 工程, 3号, 4号, 5号, 前哨站,
// 基地（底部）, 基地（顶部）} (network_postprocess.hpp:35) is index-identical
// to ArmorClass, and the lib's large-armor rule (class 1|7 -> large,
// network_postprocess.cpp: "根据类别ID判断装甲板尺寸：1（英雄）和7（基地）")
// equals the old isBigArmor (NO1|BASE). num = armor_id is only a valid
// identity mapping while BOTH facts hold — bind them to the enum here. Lib
// names are runtime strings, so the RUNTIME half of the guard lives in
// thunder::packNetArmorResults (class_name vs kLibClassNamesZh check).
constexpr int kLibLargeArmorClassHero = 1;
constexpr int kLibLargeArmorClassBase = 7;

constexpr bool kLibClassOrderAligned =
    kLibLargeArmorClassHero == static_cast<int>(ArmorClass::NO1) &&
    kLibLargeArmorClassBase == static_cast<int>(ArmorClass::BASE) &&
    static_cast<int>(ArmorClass::SENTRY) == 0 &&
    static_cast<int>(ArmorClass::NO2) == 2 &&
    static_cast<int>(ArmorClass::NO3) == 3 &&
    static_cast<int>(ArmorClass::NO4) == 4 &&
    static_cast<int>(ArmorClass::NO5) == 5 &&
    static_cast<int>(ArmorClass::OUTPOST) == 6 &&
    static_cast<int>(ArmorClass::BASE_BIG) == 8;
static_assert(kLibClassOrderAligned,
              "NNdeployment lib class order no longer matches ArmorClass — the "
              "num = armor_id identity mapping is broken; realign the lib table "
              "or ArmorClass before shipping (runtime guard only drops frames)");

static_assert(thunder::kLibClassNamesZh.size() == static_cast<std::size_t>(kArmorClassCount),
              "thunder::kLibClassNamesZh must cover every ArmorClass index");

// ECSData::MyColor values are locked for the ecsEnemyColorToLibMyColor
// translation (ThunderDetector.hpp): Red=0 / Blue=1 (serial 0x5A detect_color
// = ENEMY color; gen1 packArmorInfos keeps armors matching it). The lib's
// my_color is the OPPOSITE convention (OUR color), so the direct static_cast
// that used to sit here INVERTED the enemy-color filter — the translation in
// ThunderDetector.hpp fixes that bug. Keep the enum values locked: the
// translation and the static_assert below both rely on them.
static_assert(static_cast<int>(MyColor::Red) == 0 && static_cast<int>(MyColor::Blue) == 1,
              "ECSData MyColor enum values must stay (Red=0, Blue=1) for the "
              "ecsEnemyColorToLibMyColor translation (and the lib my_color "
              "convention, where 0=we-are-red / 1=we-are-blue)");

}  // namespace

// ============================================================================
// Pure packing seam — unit-tested in tests/thunder_detector_test.cpp
// ============================================================================

std::vector<NNArmorInfo> thunder::packNetArmorResults(
    const std::vector<NetArmorResult> & results, int roi_offset_x, int roi_offset_y,
    int * mismatch_dropped)
{
    std::vector<NNArmorInfo> armors;
    armors.reserve(results.size());
    if (mismatch_dropped != nullptr)
        *mismatch_dropped = 0;

    for (const NetArmorResult & r : results) {
        // Malformed-result guard (defensive; the lib normally guarantees 4
        // points and a bounded armor_id).
        if (r.armor_id < 0 || r.armor_id >= kArmorClassCount || r.points.size() != 4) {
            LOG(ERROR) << "[ThunderDetector] malformed result dropped: armor_id=" << r.armor_id
                       << " points=" << r.points.size();
            if (mismatch_dropped != nullptr)
                ++*mismatch_dropped;
            continue;
        }

        // RUNTIME identity guard — model-retrain / lib-table-drift protection:
        // the lib derives class_name from its own armor_id-indexed table, so a
        // mismatch here means the lib's class table no longer matches the
        // verified order. Drop loudly; never re-map, never crash.
        if (r.class_name != kLibClassNamesZh[static_cast<std::size_t>(r.armor_id)]) {
            LOG(ERROR) << "[ThunderDetector] class identity mismatch dropped: armor_id="
                       << r.armor_id << " class_name='" << r.class_name << "' expected='"
                       << kLibClassNamesZh[static_cast<std::size_t>(r.armor_id)]
                       << "' (lib table drift / retrained model?)";
            if (mismatch_dropped != nullptr)
                ++*mismatch_dropped;
            continue;
        }

        NNArmorInfo info;
        info.end_points.reserve(4);
        // Direct copy — the lib already emits TL, BL, BR, TR in original-image
        // (fed-frame) coordinates, the same order gen1 publishes. Add the ROI
        // offsets to restore FULL-sensor-frame coordinates (the hik camera
        // publishes its hardware-AOI crop; camera_info.yaml intrinsics are
        // full-frame — gen1 packArmorInfos parity).
        for (const cv::Point2d & p : r.points)
            info.end_points.emplace_back(p.x + roi_offset_x, p.y + roi_offset_y);
        info.size = r.size;
        info.num = r.armor_id;  // IDENTITY mapping — no translation table (gen2 core fix)
        switch (r.color_id) {
            case 0:
                info.nn_color = NNArmorInfo::NNColor::Blue;
                break;
            case 1:
                info.nn_color = NNArmorInfo::NNColor::Red;
                break;
            case 2:
                info.nn_color = NNArmorInfo::NNColor::White;
                break;
            default:
                // color_id 3 (purple) is already filtered inside the lib;
                // anything else here is unexpected — drop loudly.
                LOG(ERROR) << "[ThunderDetector] unexpected color_id=" << r.color_id
                           << " (armor_id=" << r.armor_id << ") dropped";
                if (mismatch_dropped != nullptr)
                    ++*mismatch_dropped;
                continue;
        }
        armors.push_back(std::move(info));
    }
    return armors;
}

std::vector<NNRuneInfo> thunder::packNetRuneResults(
    const std::vector<NetRuneResult> & results)
{
    std::vector<NNRuneInfo> infos;
    infos.reserve(results.size());

    for (const NetRuneResult & r : results) {
        NNRuneInfo info;
        // Direct named-field copy: the lib emits top/left/point_R/right/bottom
        // (network_postprocess.cpp:929-933) and the downstream solver reads
        // pts[0]=point_R, pts[1]=left, pts[2]=top, pts[3]=right, pts[4]=bottom
        // (RmTrackerManager.cpp:170-175) — gen1 packRuneInfos produced the
        // identical layout from its own RuneFeaturePoints.
        info.point_R = cv::Point(r.point_R);
        info.left = cv::Point(r.left);
        info.top = cv::Point(r.top);
        info.right = cv::Point(r.right);
        info.bottom = cv::Point(r.bottom);
        info.class_id = r.class_id;  // carried verbatim; zero readers today
        infos.push_back(std::move(info));
    }
    return infos;
}

// ============================================================================
// Plugin
// ============================================================================

ThunderDetector::ThunderDetector() : ThunderDetector("ThunderDetector.json") {}

ThunderDetector::ThunderDetector(std::string config_name) : config_name_(std::move(config_name)) {}

const char * ThunderDetector::imageTopic() const
{
    return plugin_topics::kImageFront;
}

const char * ThunderDetector::nnTopic() const
{
    return plugin_topics::kNnFront;
}

const char * ThunderDetector::metricTopic() const
{
    return "/det_metrics_front";
}

void ThunderDetector::declare(app::Context & context)
{
    // --- communication contract (compile-time topics; identical to the retired gen1 front detector) ---
    context.declare_input_buffer<InputFrame>(this, imageTopic());
    context.declare_output_buffer<InputFrameWithNNResults>(this, nnTopic());

    // --- config parse + validation, fail-fast (README §1.2; NO model load here) ---
    const std::filesystem::path config_path =
        common::executableRoot() / "config" / "plugins" / config_name_;
    ReJson rej(config_path);
    if (!rej.config_.isOpened())
        throw std::runtime_error("ThunderDetector: cannot open config " + config_path.string());
    cv::FileStorage & fs = rej.config_;

    const std::string model_rel = common::readRequired<std::string>(fs, "model_path", "ThunderDetector");
    const std::string camera_info_rel = common::readRequired<std::string>(fs, "camera_info_path", "ThunderDetector");
    device_ = common::readRequired<std::string>(fs, "device", "ThunderDetector");
    confidence_threshold_ = common::readRequired<float>(fs, "confidence_threshold", "ThunderDetector");

    // Optional ROI restore overrides (defaults = front camera AOI, see header).
    if (const cv::FileNode n = fs["roi_offset_x"]; !n.empty())
        n >> roi_offset_x_;
    if (const cv::FileNode n = fs["roi_offset_y"]; !n.empty())
        n >> roi_offset_y_;

    if (const cv::FileNode n = fs["infer_mode"]; !n.empty())
        n >> infer_mode_;
    if (infer_mode_ != "sync" && infer_mode_ != "async")
        throw std::runtime_error("ThunderDetector: 'infer_mode' must be \"sync\" or \"async\", got \"" +
                                 infer_mode_ + "\"");

    if (device_.empty())
        throw std::runtime_error("ThunderDetector: 'device' must not be empty");
    if (confidence_threshold_ <= 0.0f || confidence_threshold_ >= 1.0f)
        throw std::runtime_error("ThunderDetector: 'confidence_threshold' must be in (0,1)");
    if (roi_offset_x_ < 0 || roi_offset_y_ < 0)
        throw std::runtime_error("ThunderDetector: roi offsets must be >= 0");

    // Cross-config startup assertion (first in repo, gen1 parity): the
    // ROI restore offset must equal the camera manager's hardware AOI offset
    // (defaults above = front camera (0,112); rear config overrides to (0,0)).
    {
        const std::string camera_cfg = config_name_.find("Rear") != std::string::npos
                                           ? "RearCameraManager.json"
                                           : "CameraManager.json";
        const std::string detector_name =
            config_name_.substr(0, config_name_.rfind(".json"));
        common::assertRoiConsistent(roi_offset_x_, roi_offset_y_, detector_name, camera_cfg);
    }

    // NMS / top-k / num-conf / detect-color live INSIDE the lib (single
    // threshold; enemy color arrives per frame via ECS enemy_color) — that is
    // why this config intentionally has no such keys.

    // Executable-relative path resolution (common/paths.hpp parity).
    const std::filesystem::path root = common::executableRoot();
    model_path_ = root / model_rel;
    if (!std::filesystem::exists(model_path_))
        throw std::runtime_error("ThunderDetector: model not found: " + model_path_.string());

    // --- rune config (plan task 8; front-only — RearThunderDetector overrides
    // hasRuneBranch() so its config carries no rune keys) ---
    if (hasRuneBranch())
    {
        const std::string rune_model_rel = common::readRequired<std::string>(fs, "rune_model_path", "ThunderDetector");
        if (rune_model_rel.empty())
            throw std::runtime_error("ThunderDetector: 'rune_model_path' must not be empty");
        rune_model_path_ = root / rune_model_rel;
        if (!std::filesystem::exists(rune_model_path_))
            throw std::runtime_error("ThunderDetector: rune model not found: " +
                                     rune_model_path_.string());

        const cv::FileNode rune_node = fs["rune"];
        if (!rune_node.empty() && rune_node.isMap()) {
            if (const auto n = rune_node["device"]; !n.empty())
                n >> rune_device_;
            if (const auto n = rune_node["confidence_threshold"]; !n.empty())
                n >> rune_confidence_threshold_;
        }
        if (rune_device_.empty())
            throw std::runtime_error("ThunderDetector: rune 'device' must not be empty");
        if (rune_confidence_threshold_ <= 0.0f || rune_confidence_threshold_ >= 1.0f)
            throw std::runtime_error("ThunderDetector: rune 'confidence_threshold' must be in (0,1)");
    }

    // Validate camera intrinsics up front (fail-fast parity with the gen1
    // front detector; the downstream tracker's PnP depends on this file being
    // loadable).
    const common::CameraInfoYaml cam = common::loadCameraInfoYaml(root / camera_info_rel);
    if (cam.camera_matrix.rows != 3 || cam.camera_matrix.cols != 3)
        throw std::runtime_error("ThunderDetector: camera_matrix must be 3x3");

    LOG(INFO) << "[ThunderDetector] declare OK: model=" << model_path_.string()
              << " device=" << device_ << " infer_mode=" << infer_mode_
              << " conf=" << confidence_threshold_
              << " roi=(" << roi_offset_x_ << "," << roi_offset_y_ << ")"
              << " rune_model=" << rune_model_path_.string() << " rune_device=" << rune_device_;
}

bool ThunderDetector::ensureModelLoaded()
{
    if (model_)
        return true;

    const auto now = std::chrono::steady_clock::now();
    if (!load_pending_ && now - last_load_attempt_ < std::chrono::seconds(1))
        return false;  // 1 Hz retry rate limit (README §1.2)
    load_pending_ = false;
    last_load_attempt_ = now;

    // Direct-argument construction (plan 5b): sync inference, OpenVINO
    // backend, auto-detected postprocessor from the model's output shape.
    // First compile on GPU can take ~6s — happens once, inside process(),
    // never in declare().
    const std::string requested = device_.empty() ? std::string("CPU") : device_;
    try {
        model_ = std::make_unique<ArmorModel>(
            model_path_.string(), infer_mode_, "openvino", requested, confidence_threshold_,
            "auto_detect");
        async_active_ = (infer_mode_ == "async");
        frame_delay_.reset();
        LOG(INFO) << "[ThunderDetector] model loaded: " << model_path_.string()
                  << " on device '" << requested << "' infer_mode=" << infer_mode_;
        return true;
    } catch (const std::exception & e) {
        LOG(WARNING) << "[ThunderDetector] load on device '" << requested
                     << "' failed: " << e.what();
        model_.reset();
    }

    if (requested != "CPU") {
        try {
            model_ = std::make_unique<ArmorModel>(
                model_path_.string(), "sync", "openvino", "CPU", confidence_threshold_,
                "auto_detect");
            async_active_ = false;  // fallback is always sync
            frame_delay_.reset();
            LOG(WARNING) << "[ThunderDetector] GPU unavailable — fell back to CPU device"
                         << " (requested '" << requested << "')";
            return true;
        } catch (const std::exception & e) {
            LOG(WARNING) << "[ThunderDetector] CPU fallback also failed: " << e.what()
                         << " — retrying at 1 Hz";
            model_.reset();
        }
    }
    return false;
}

bool ThunderDetector::ensureRuneModelLoaded()
{
    if (rune_model_)
        return true;

    const auto now = std::chrono::steady_clock::now();
    if (!rune_load_pending_ && now - last_rune_load_attempt_ < std::chrono::seconds(1))
        return false;  // 1 Hz retry rate limit
    rune_load_pending_ = false;
    last_rune_load_attempt_ = now;

    // Direct-argument construction (plan 8a): sync inference, OpenVINO backend,
    // auto-detected rune postprocessor (18x6300 output). First compile happens
    // inside process(), never in declare() — same lazy contract as the armor model.
    const std::string requested = rune_device_.empty() ? std::string("CPU") : rune_device_;
    try {
        rune_model_ = std::make_unique<RuneModel>(
            rune_model_path_.string(), "sync", "openvino", requested,
            rune_confidence_threshold_, "auto_detect");
        LOG(INFO) << "[ThunderDetector] rune model loaded: " << rune_model_path_.string()
                  << " on device '" << requested << "'";
        return true;
    } catch (const std::exception & e) {
        LOG(WARNING) << "[ThunderDetector] rune load on device '" << requested
                     << "' failed: " << e.what();
        rune_model_.reset();
    }

    if (requested != "CPU") {
        try {
            rune_model_ = std::make_unique<RuneModel>(
                rune_model_path_.string(), "sync", "openvino", "CPU",
                rune_confidence_threshold_, "auto_detect");
            LOG(WARNING) << "[ThunderDetector] rune GPU unavailable — fell back to CPU"
                         << " (requested '" << requested << "')";
            return true;
        } catch (const std::exception & e) {
            LOG(WARNING) << "[ThunderDetector] rune CPU fallback also failed: " << e.what()
                         << " — retrying at 1 Hz";
            rune_model_.reset();
        }
    }
    return false;
}

void ThunderDetector::process(const app::Context & context)
{
    try {
        if (!input_) {
            input_.emplace(context.get_buffer_subscriber<InputFrame>(this, imageTopic()));
            output_.emplace(context.get_buffer_publisher<InputFrameWithNNResults>(this, nnTopic()));
        }
        // Foxglove latency/det-count publisher: created once and cached
        // (README §5.1 — never create per frame). Lazy-created on the first
        // round where the ("detector","metrics") switch is enabled; the cached
        // member keeps it alive across subsequent switch flips. Topic is
        // per-camera via metricTopic() (front/rear no longer collide).
        if (foxglove_viz::viz::topic_enabled("detector", "metrics") && !det_metric_pub_) {
            det_metric_pub_ = foxglove_viz::global_foxglove_server()
                                  .create_publisher<double, int64_t>(
                                  metricTopic(), {"latency_ms", "det_count"});
        }

        // Non-blocking poll (CRITICAL, gen1 parity):
        // ThunderDetector is an AttachTo companion of FrontCameraManager
        // (same thread group). The group's ONLY blocking wait is the camera
        // SDK getFrame(); a blocking wait_pop() here deadlocks the group at
        // startup (round 1: camera opens but pushes no frame -> wait_pop
        // sleeps forever -> the camera is never scheduled again). Empty
        // round: return immediately; the group head paces the loop.
        const auto frame_opt = input_->try_pop();
        if (!frame_opt)
            return;
        InputFrame frame = std::move(*frame_opt);

        InputFrameWithNNResults result;
        result.input_frame = std::move(frame);
        const AimMode mode = result.input_frame.ecs_data.mode;

        // G19 parity: the rune gate is the FIRST branch — AutoAim executes
        // zero rune code. hasRuneBranch() keeps RearThunderDetector rune-free.
        if (hasRuneBranch() && rune::isRuneMode(mode)) {
            // The armor model is bypassed: drop the held frame so the stale
            // in-flight async result is never paired with a newer frame.
            frame_delay_.reset();
            if (!ensureRuneModelLoaded()) {
                output_->push(std::move(result));  // empty = lost frame (downstream keeps flowing)
                return;
            }
            // The lib's rune input contract is a plain BGR Mat (same as the
            // armor path); the hik camera publishes RGB8, so convert once.
            cv::cvtColor(result.input_frame.img, bgr_buffer_, cv::COLOR_RGB2BGR);

            const std::vector<NetRuneResult> rune_results = rune_model_->netProcess(bgr_buffer_);
            result.nn_rune_infos = thunder::packNetRuneResults(rune_results);
            output_->push(std::move(result));

            ++rune_cycles_;
            if (rune_cycles_ == 1 || rune_cycles_ % 100 == 0)
                LOG(INFO) << "[ThunderDetector] processed " << rune_cycles_
                          << " rune frames, last runes=" << result.nn_rune_infos.size();
            return;
        }

        if (!ensureModelLoaded())
            return;  // not loaded yet — drop this frame, retry next round (gen1 parity)

        // Per-frame enemy-color selection from the serial ECS data (NEVER a
        // static config key — runtime color changes must take effect
        // immediately). SEMANTIC-INVERSION BUG: ECSData.enemy_color carries the
        // 0x5A detect_color = ENEMY color (gen1 packArmorInfos KEEPS armors
        // matching it), while the lib's my_color means OUR color — 1 = we are
        // blue (lib keeps red), 0 = we are red (lib keeps blue)
        // (network_postprocess.cpp:184-186). A direct static_cast therefore
        // inverted the filter (enemy=Blue -> lib kept RED, the wrong side);
        // ecsEnemyColorToLibMyColor translates enemy -> ours.
        const int lib_my_color = thunder::ecsEnemyColorToLibMyColor(result.input_frame.ecs_data.enemy_color);

        // The lib's input contract is a plain BGR Mat (letterbox + BGR->RGB +
        // normalize are handled INSIDE — do not preprocess further). The hik
        // camera publishes RGB8 frames (hik_camera.cpp MV_CC_ConvertPixelType
        // -> PixelType_Gvsp_RGB8_Packed), so convert once here.
        cv::cvtColor(result.input_frame.img, bgr_buffer_, cv::COLOR_RGB2BGR);

        const auto infer_start = std::chrono::steady_clock::now();
        const std::vector<NetArmorResult> net_results = model_->netProcess(bgr_buffer_, lib_my_color);
        const double latency_ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - infer_start)
                .count();

        if (async_active_) {
            // Async: net_results belong to the frame submitted on the PREVIOUS
            // call. Hold the current frame, publish the previous one with its
            // own image / timestamp / ECS data. No previous frame (start-up or
            // right after rune mode) -> the result belongs to nothing: discard.
            std::optional<InputFrame> previous = frame_delay_.exchange(std::move(result.input_frame));
            if (!previous)
                return;
            result.input_frame = std::move(*previous);
        }

        // Points arrive in FED-frame (ROI-cropped) coordinates; the pack seam
        // restores full-frame coords, applies the identity num = armor_id
        // mapping and runs the class_name runtime guard.
        int mismatch_dropped = 0;
        result.nn_armor_infos =
            thunder::packNetArmorResults(net_results, roi_offset_x_, roi_offset_y_, &mismatch_dropped);
        const std::size_t num_armors = result.nn_armor_infos.size();

        // Foxglove JPEG stream (~15 Hz cap, gen1 parity): the bgr Mat is
        // already BGR (imencode-friendly), boxes drawn from the raw lib
        // results in FED-frame coordinates (viz matches the visible crop).
        if (foxglove_viz::viz::topic_enabled("detector", imageTopic())) {
            const auto viz_now = std::chrono::steady_clock::now();
            if (viz_now - last_image_viz_ >= std::chrono::milliseconds(66)) {
                last_image_viz_ = viz_now;
                if (!image_pub_)
                    image_pub_ = foxglove_viz::ImagePublisher::create(
                        std::string("/") + imageTopic());
                for (const NetArmorResult & r : net_results) {
                    if (r.armor_id < 0 || r.armor_id >= kArmorClassCount ||
                        r.points.size() != 4)
                        continue;
                    const cv::Scalar color =
                        r.color_id == 1 ? cv::Scalar(0, 0, 255)
                                        : (r.color_id == 0 ? cv::Scalar(255, 0, 0)
                                                           : cv::Scalar(0, 255, 0));
                    std::vector<cv::Point> poly;
                    poly.reserve(r.points.size());
                    for (const cv::Point2d & p : r.points)
                        poly.emplace_back(cvRound(p.x), cvRound(p.y));
                    cv::polylines(bgr_buffer_, poly, true, color, 2);
                    // ASCII authority-table label (putText cannot render CJK).
                    cv::putText(
                        bgr_buffer_, kArmorClassNames[static_cast<std::size_t>(r.armor_id)],
                        poly.front(), cv::FONT_HERSHEY_SIMPLEX, 0.6, color, 2);
                }
                image_pub_->publish_jpeg(bgr_buffer_, imageTopic(), 80);
            }
        }

        // ALWAYS publish (even zero detections — downstream tracker expects
        // the topic to flow; gen1 parity).
        output_->push(std::move(result));

        if (det_metric_pub_)
            det_metric_pub_->publish(latency_ms, static_cast<int64_t>(num_armors));

        ++process_cycles_;
        if (process_cycles_ == 1 || process_cycles_ % 100 == 0)
            LOG(INFO) << "[ThunderDetector] processed " << process_cycles_
                      << " frames, last armors=" << num_armors
                      << " (dropped_by_guard_total_context: " << mismatch_dropped << " this frame)";
    } catch (const std::exception & e) {
        // G8: nothing may escape process() (runtime threads are bare while(true)).
        LOG(WARNING) << "[ThunderDetector] process error: " << e.what();
    }
}

REGISTER_PLUGIN("ThunderDetector", ThunderDetector)
