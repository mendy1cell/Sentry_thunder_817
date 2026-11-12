#pragma once
// ============================================================================
// classic_detector — ROS-free port of the rm_vision_ws "armor_detector" classic
// OpenCV pipeline (migration plan T10: config-swappable alternative to the
// OpenVINO front NN detector on the SAME topics image_front -> nn_front).
//
// Sources (behavior parity, filter/classifier math untouched):
//   - rm_vision_ws/src/rm_auto_aim/armor_detector/include/armor_detector/armor.hpp
//     (Light / Armor / ArmorType, RED=0 BLUE=1)
//   - .../armor_detector/src/detector.cpp
//     (gray + binary threshold, findLights contour geometry filter,
//     matchLights pairing + isArmor small/large judgement by light-center
//     distance, containLight occlusion check)
//   - .../armor_detector/src/number_classifier.cpp
//     (mlp.onnx 20x28 number classification, softmax, threshold + ignore
//     "negative" + armor-type/number consistency erase)
//   - .../armor_detector/src/light_corner_corrector.cpp  (PCA corner refine)
//   - .../armor_detector/src/pnp_solver.cpp  (IPPE PnP, small/large 3D points)
//
// Everything ROS / ament_index / package:// / auto_aim_interfaces debug msgs
// is stripped; model/label/camera-info paths come from the plugin JSON.
//
// Pure function seams exposed for tests (tests/classic_detector_test.cpp):
//   1. Detector::findLights / matchLights  (synthetic light-bar image)
//   2. NumberClassifier (real mlp.onnx on CPU)
//   3. PnPSolver::solvePnP  (synthetic corners -> known distance, IPPE)
//   4. LightCornerCorrector::correctCorners (PCA)
//   5. packClassicArmorInfos (framework NNArmorInfo packing)
//
// Deliberate deviations from the source (mechanics only, zero math change):
//   - Input images follow this frame's camera layout, RGB8 packed
//     (hik_camera.cpp PixelType_Gvsp_RGB8_Packed), identical to the source's
//     cv_bridge "rgb8": channel 0 = R, channel 2 = B (findLights color vote
//     and COLOR_RGB2GRAY keep the source convention).
//   - Debug-only members (debug_lights / debug_armors msgs, getAllNumbersImage,
//     drawResults) are not ported — they existed solely for ROS debug topics.
//   - PnPSolver is a parity seam for tests; in the assembled chain PnP is
//     solved downstream by TrackerManager::ArmorPnPSolver from the published
//     end_points (same role the gen1 PnP seam played, T5).
// ============================================================================
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>

#include "type/InputFrameWithNNResults.hpp"

namespace rm_auto_aim
{

// --- armor.hpp parity --------------------------------------------------------
inline constexpr int RED = 0;
inline constexpr int BLUE = 1;

enum class ArmorType
{
    SMALL,
    LARGE,
    INVALID
};

struct Light : public cv::RotatedRect
{
    Light() = default;
    explicit Light(cv::RotatedRect box) : cv::RotatedRect(box)
    {
        cv::Point2f p[4];
        box.points(p);
        std::sort(p, p + 4, [](const cv::Point2f & a, const cv::Point2f & b) { return a.y < b.y; });
        top = (p[0] + p[1]) / 2;
        bottom = (p[2] + p[3]) / 2;

        length = cv::norm(top - bottom);
        width = cv::norm(p[0] - p[1]);

        tilt_angle = std::atan2(std::abs(top.x - bottom.x), std::abs(top.y - bottom.y));
        tilt_angle = tilt_angle / CV_PI * 180;

        axis = top - bottom;
        axis = axis / cv::norm(axis);
    }

    int color = -1;  // RED / BLUE (set by findLights color vote)
    cv::Point2f top, bottom;
    double length = 0.0;
    double width = 0.0;
    float tilt_angle = 0.0f;
    cv::Point2f axis;  // 灯条单位方向向量（由 bottom 指向 top）
};

struct Armor
{
    Armor() = default;
    Armor(const Light & l1, const Light & l2)
    {
        if (l1.center.x < l2.center.x) {
            left_light = l1, right_light = l2;
        } else {
            left_light = l2, right_light = l1;
        }
        center = (left_light.center + right_light.center) / 2;
    }

    // Light pairs part
    Light left_light, right_light;
    cv::Point2f center;
    ArmorType type = ArmorType::INVALID;

    // Number part
    cv::Mat number_img;
    std::string number;
    float confidence = 0.0f;
    std::string classfication_result;
};

// --- light_corner_corrector.hpp parity ----------------------------------------

struct SymmetryAxis
{
    cv::Point2f centroid;
    cv::Point2f direction;
    float mean_val = 0.0f;  // Mean brightness
};

// PCA 灯条角点修正器：先用 PCA 求灯条对称轴，再沿轴按亮度梯度找角点。
class LightCornerCorrector
{
public:
    explicit LightCornerCorrector() noexcept {}

    void correctCorners(Armor & armor, const cv::Mat & gray_img);

private:
    [[nodiscard]] SymmetryAxis findSymmetryAxis(const cv::Mat & gray_img, const Light & light);
    [[nodiscard]] cv::Point2f findCorner(
        const cv::Mat & gray_img, const Light & light, const SymmetryAxis & axis,
        const std::string & order);
};

// --- number_classifier.hpp parity ---------------------------------------------

class NumberClassifier
{
public:
    NumberClassifier(
        const std::string & model_path, const std::string & label_path, const double threshold,
        const std::vector<std::string> & ignore_classes = {});

    void extractNumbers(const cv::Mat & src, std::vector<Armor> & armors);

    void classify(std::vector<Armor> & armors);

    double threshold;

private:
    cv::dnn::Net net_;
    std::vector<std::string> class_names_;
    std::vector<std::string> ignore_classes_;
};

// --- pnp_solver.hpp parity (IPPE, small/large 3D points) ----------------------

class PnPSolver
{
public:
    PnPSolver(const std::array<double, 9> & camera_matrix,
              const std::vector<double> & distortion_coefficients);

    // Get 3d position (rvec/tvec, camera optical frame)
    bool solvePnP(const Armor & armor, cv::Mat & rvec, cv::Mat & tvec);

    // Calculate the distance between armor center and image center
    [[nodiscard]] float calculateDistanceToCenter(const cv::Point2f & image_point) const;

private:
    cv::Mat camera_matrix_;
    cv::Mat dist_coeffs_;

    // Unit: mm
    static constexpr float SMALL_ARMOR_WIDTH = 135;
    static constexpr float SMALL_ARMOR_HEIGHT = 55;
    static constexpr float LARGE_ARMOR_WIDTH = 225;
    static constexpr float LARGE_ARMOR_HEIGHT = 55;

    // Four vertices of armor in 3d
    std::vector<cv::Point3f> small_armor_points_;
    std::vector<cv::Point3f> large_armor_points_;
};

// --- detector.hpp parity -------------------------------------------------------

class Detector
{
public:
    struct LightParams
    {
        // width / height
        double min_ratio;
        double max_ratio;
        // vertical angle
        double max_angle;
    };

    struct ArmorParams
    {
        double min_light_ratio;
        // light pairs distance
        double min_small_center_distance;
        double max_small_center_distance;
        double min_large_center_distance;
        double max_large_center_distance;
        // horizontal angle
        double max_angle;
    };

    Detector(const int & bin_thres, const int & color, const LightParams & l, const ArmorParams & a);

    std::vector<Armor> detect(const cv::Mat & input);

    cv::Mat preprocessImage(const cv::Mat & input);
    std::vector<Light> findLights(const cv::Mat & rbg_img, const cv::Mat & binary_img);
    std::vector<Armor> matchLights(const std::vector<Light> & lights);

    int binary_thres;
    int detect_color;
    LightParams l;
    ArmorParams a;

    std::unique_ptr<NumberClassifier> classifier;
    std::unique_ptr<LightCornerCorrector> corner_corrector;  // PCA 灯条角点修正器（可为空）
    cv::Mat gray_img;  // 灰度图，供角点修正使用

    cv::Mat binary_img;

private:
    bool isLight(const Light & possible_light);
    bool containLight(
        const Light & light_1, const Light & light_2, const std::vector<Light> & lights);
    ArmorType isArmor(const Light & light_1, const Light & light_2);

    std::vector<Light> lights_;
    std::vector<Armor> armors_;
};

// --- framework packing seam ----------------------------------------------------
//
// Classic Armors -> framework NNArmorInfo on the SAME packing convention as
// ThunderDetector (T5 lineage, consumes the identical kNnFront topic downstream):
//   end_points : 4 Point2d, full-image coordinates, model order TL, BL, BR, TR
//                (= left_light.top / .bottom, right_light.bottom / .top —
//                AFTER the PCA corner correction, source parity: numbers are
//                classified on the raw corners, correction only refines PnP)
//   size       : 0 = small, 1 = large (isArmor judges by light-center distance)
//   num        : index into nndet::kArmorNames (label "guard"->0, "1"->1 ...
//                "base"->7); armors whose label has no table entry are skipped
//                ("negative" is already erased by classify)
//   nn_color   : detect/enemy color (every matched light passed the
//                detect-color vote, the 0x5A "detect_color = enemy color"
//                inverse-color convention, gen1 packArmorInfos parity)
[[nodiscard]] std::vector<NNArmorInfo> packClassicArmorInfos(
    const std::vector<Armor> & armors, int detect_color);

}  // namespace rm_auto_aim
