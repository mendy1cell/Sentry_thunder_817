#include "ClassicDetector.hpp"

#include <algorithm>
#include <stdexcept>

#include <glog/logging.h>

#include "class_loader.hpp"
#include "common/camera_info.hpp"
#include "common/json.hpp"
#include "common/paths.hpp"
#include "json/ReJson.hpp"
#include "plugin_topics.hpp"

namespace
{

// String array reader (FileStorage JSON seq), falling back to the source
// default {"negative"} (node_params.yaml ignore_classes parity).
std::vector<std::string> readIgnoreClasses(cv::FileStorage & fs)
{
    std::vector<std::string> result;
    const cv::FileNode node = fs["ignore_classes"];
    if (node.isSeq()) {
        for (const cv::FileNode & element : node) {
            std::string entry;
            element >> entry;
            if (!entry.empty())
                result.push_back(std::move(entry));
        }
    }
    if (result.empty())
        result = {"negative"};
    return result;
}

}  // namespace

void ClassicDetector::declare(app::Context & context)
{
    // --- communication contract: EXACTLY ThunderDetector's topics (swap-in seam) ---
    context.declare_input_buffer<InputFrame>(this, plugin_topics::kImageFront);
    context.declare_output_buffer<InputFrameWithNNResults>(this, plugin_topics::kNnFront);

    // --- config parse + validation, fail-fast (README §1) ---
    const std::filesystem::path config_path =
        common::executableRoot() / "config" / "plugins" / "ClassicDetector.json";
    ReJson rej(config_path);
    if (!rej.config_.isOpened())
        throw std::runtime_error("ClassicDetector: cannot open config " + config_path.string());
    cv::FileStorage & fs = rej.config_;

    binary_thres_ = common::readRequired<int>(fs, "binary_thres", "ClassicDetector");

    light_params_.min_ratio = common::readRequired<double>(fs, "light_min_ratio", "ClassicDetector");
    light_params_.max_ratio = common::readRequired<double>(fs, "light_max_ratio", "ClassicDetector");
    light_params_.max_angle = common::readRequired<double>(fs, "light_max_angle", "ClassicDetector");

    armor_params_.min_light_ratio = common::readRequired<double>(fs, "armor_min_light_ratio", "ClassicDetector");
    armor_params_.min_small_center_distance =
        common::readRequired<double>(fs, "armor_min_small_center_distance", "ClassicDetector");
    armor_params_.max_small_center_distance =
        common::readRequired<double>(fs, "armor_max_small_center_distance", "ClassicDetector");
    armor_params_.min_large_center_distance =
        common::readRequired<double>(fs, "armor_min_large_center_distance", "ClassicDetector");
    armor_params_.max_large_center_distance =
        common::readRequired<double>(fs, "armor_max_large_center_distance", "ClassicDetector");
    armor_params_.max_angle = common::readRequired<double>(fs, "armor_max_angle", "ClassicDetector");

    classifier_threshold_ = common::readRequired<double>(fs, "classifier_threshold", "ClassicDetector");
    ignore_classes_ = readIgnoreClasses(fs);
    use_pca_ = common::readRequired<int>(fs, "use_pca", "ClassicDetector") != 0;

    const std::string model_rel = common::readRequired<std::string>(fs, "model_path", "ClassicDetector");
    const std::string label_rel = common::readRequired<std::string>(fs, "label_path", "ClassicDetector");
    const std::string camera_info_rel = common::readRequired<std::string>(fs, "camera_info_path", "ClassicDetector");

    if (binary_thres_ <= 0 || binary_thres_ > 255)
        throw std::runtime_error("ClassicDetector: 'binary_thres' must be in (0,255]");
    if (!(light_params_.min_ratio > 0.0) || !(light_params_.min_ratio < light_params_.max_ratio))
        throw std::runtime_error("ClassicDetector: light ratio params must satisfy 0 < min < max");
    if (!(armor_params_.min_light_ratio > 0.0) || !(armor_params_.min_light_ratio <= 1.0))
        throw std::runtime_error("ClassicDetector: 'armor_min_light_ratio' must be in (0,1]");
    if (!(classifier_threshold_ > 0.0) || !(classifier_threshold_ < 1.0))
        throw std::runtime_error("ClassicDetector: 'classifier_threshold' must be in (0,1)");
    if (!(armor_params_.min_small_center_distance <= armor_params_.max_small_center_distance) ||
        !(armor_params_.min_large_center_distance <= armor_params_.max_large_center_distance))
        throw std::runtime_error("ClassicDetector: armor center-distance min/max inverted");

    // Executable-relative path resolution (common/paths.hpp, main.cpp:179-181 parity).
    const std::filesystem::path root = common::executableRoot();
    model_path_ = root / model_rel;
    label_path_ = root / label_rel;
    if (!std::filesystem::exists(model_path_))
        throw std::runtime_error("ClassicDetector: model not found: " + model_path_.string());
    if (!std::filesystem::exists(label_path_))
        throw std::runtime_error("ClassicDetector: label file not found: " + label_path_.string());

    // Validate camera intrinsics up front (fail-fast; PnP consumers depend on
    // it). OpenCV 4.6 YAML-header compat lives in common::loadCameraInfoYaml.
    camera_info_path_ = root / camera_info_rel;
    const common::CameraInfoYaml cam = common::loadCameraInfoYaml(camera_info_path_);
    if (cam.camera_matrix.rows != 3 || cam.camera_matrix.cols != 3)
        throw std::runtime_error("ClassicDetector: camera_matrix must be 3x3");

    // No ROI cross-config assertion here: ClassicDetector consumes the camera's
    // published frame with no ROI-crop/restore concept (no roi_offset keys in
    // ClassicDetector.json), so there is no offset contract to guard.

    LOG(INFO) << "[ClassicDetector] declare OK: binary_thres=" << binary_thres_
              << " classifier_threshold=" << classifier_threshold_
              << " use_pca=" << (use_pca_ ? 1 : 0)
              << " model=" << model_path_.string()
              << " (swap-in alternative to ThunderDetector on image_front/nn_front;"
                 " never assemble both in one list)";
}

bool ClassicDetector::ensureCoreLoaded()
{
    if (core_)
        return true;

    const auto now = std::chrono::steady_clock::now();
    if (!load_pending_ && now - last_load_attempt_ < std::chrono::seconds(1))
        return false;  // 1 Hz retry rate limit
    load_pending_ = false;
    last_load_attempt_ = now;

    try {
        auto core = std::make_unique<rm_auto_aim::Detector>(
            binary_thres_, rm_auto_aim::RED, light_params_, armor_params_);

        core->classifier = std::make_unique<rm_auto_aim::NumberClassifier>(
            model_path_.string(), label_path_.string(), classifier_threshold_, ignore_classes_);

        if (use_pca_)
            core->corner_corrector = std::make_unique<rm_auto_aim::LightCornerCorrector>();

        core_ = std::move(core);
        LOG(INFO) << "[ClassicDetector] classifier loaded: " << model_path_.string()
                  << " (mlp.onnx on CPU)";
        return true;
    } catch (const std::exception & e) {
        LOG(WARNING) << "[ClassicDetector] core load failed: " << e.what() << " — retrying at 1 Hz";
    }
    return false;
}

void ClassicDetector::process(const app::Context & context)
{
    try {
        if (!input_) {
            input_.emplace(context.get_buffer_subscriber<InputFrame>(this, plugin_topics::kImageFront));
            output_.emplace(
                context.get_buffer_publisher<InputFrameWithNNResults>(this, plugin_topics::kNnFront));
        }

        if (!ensureCoreLoaded())
            return;

        // Single blocking wait (G13 blocking contract): one image per process.
        InputFrame frame = input_->wait_pop();

        // Per-frame enemy color from the ecs snapshot packed with the frame
        // (source parity: detectArmors() refreshed detect_color every image).
        core_->detect_color =
            frame.ecs_data.enemy_color == MyColor::Red ? rm_auto_aim::RED : rm_auto_aim::BLUE;

        std::vector<rm_auto_aim::Armor> armors = core_->detect(frame.img);

        InputFrameWithNNResults result;
        result.input_frame = std::move(frame);
        result.nn_armor_infos = rm_auto_aim::packClassicArmorInfos(armors, core_->detect_color);
        const std::size_t num_armors = result.nn_armor_infos.size();
        output_->push(std::move(result));

        ++process_cycles_;
        if (process_cycles_ == 1 || process_cycles_ % 100 == 0)
            LOG(INFO) << "[ClassicDetector] processed " << process_cycles_
                      << " frames, last armors=" << num_armors;
    } catch (const std::exception & e) {
        // G8: nothing may escape process() (runtime threads are bare while(true)).
        LOG(WARNING) << "[ClassicDetector] process error: " << e.what();
    }
}

REGISTER_PLUGIN("ClassicDetector", ClassicDetector)
