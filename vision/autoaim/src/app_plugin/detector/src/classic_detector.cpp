// classic_detector.cpp — verbatim algorithm port of the rm_vision_ws classic
// armor_detector (see classic_detector.hpp header for the source map and the
// deliberate deviations). Debug-message plumbing is stripped; every filter
// constant, comparison and threshold is source parity.
#include "classic_detector.hpp"

#include <algorithm>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <sstream>
#include <stdexcept>

#include <opencv2/calib3d.hpp>
#include <opencv2/core/base.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/imgproc.hpp>

#include "type/ArmorClass.hpp"

namespace rm_auto_aim
{

// ============================================================================
// Detector (detector.cpp parity)
// ============================================================================

Detector::Detector(
    const int & bin_thres, const int & color, const LightParams & l, const ArmorParams & a)
: binary_thres(bin_thres), detect_color(color), l(l), a(a)
{
}

std::vector<Armor> Detector::detect(const cv::Mat & input)
{
    binary_img = preprocessImage(input);
    lights_ = findLights(input, binary_img);
    armors_ = matchLights(lights_);

    if (!armors_.empty()) {
        classifier->extractNumbers(input, armors_);
        classifier->classify(armors_);

        // PCA 角点修正（数字识别使用原始角点，修正仅作用于后续 PnP）
        if (corner_corrector != nullptr) {
            for (auto & armor : armors_) {
                corner_corrector->correctCorners(armor, gray_img);
            }
        }
    }

    return armors_;
}

cv::Mat Detector::preprocessImage(const cv::Mat & rgb_img)
{
    cv::cvtColor(rgb_img, gray_img, cv::COLOR_RGB2GRAY);

    cv::Mat binary_img;
    cv::threshold(gray_img, binary_img, binary_thres, 255, cv::THRESH_BINARY);

    return binary_img;
}

std::vector<Light> Detector::findLights(const cv::Mat & rbg_img, const cv::Mat & binary_img)
{
    using std::vector;
    vector<vector<cv::Point>> contours;
    vector<cv::Vec4i> hierarchy;
    cv::findContours(binary_img, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    vector<Light> lights;

    for (const auto & contour : contours) {
        if (contour.size() < 5) continue;

        auto r_rect = cv::minAreaRect(contour);
        auto light = Light(r_rect);

        if (isLight(light)) {
            auto rect = light.boundingRect();
            if (  // Avoid assertion failed
                0 <= rect.x && 0 <= rect.width && rect.x + rect.width <= rbg_img.cols &&
                0 <= rect.y && 0 <= rect.height && rect.y + rect.height <= rbg_img.rows) {
                int sum_r = 0, sum_b = 0;
                auto roi = rbg_img(rect);
                // Iterate through the ROI
                for (int i = 0; i < roi.rows; i++) {
                    for (int j = 0; j < roi.cols; j++) {
                        if (cv::pointPolygonTest(
                                contour, cv::Point2f(j + rect.x, i + rect.y), false) >= 0) {
                            // if point is inside contour
                            // (RGB input, source parity: channel 0 = red)
                            sum_r += roi.at<cv::Vec3b>(i, j)[0];
                            sum_b += roi.at<cv::Vec3b>(i, j)[2];
                        }
                    }
                }
                // Sum of red pixels > sum of blue pixels ?
                light.color = sum_r > sum_b ? RED : BLUE;
                lights.emplace_back(light);
            }
        }
    }

    return lights;
}

bool Detector::isLight(const Light & light)
{
    // The ratio of light (short side / long side)
    float ratio = light.width / light.length;
    bool ratio_ok = l.min_ratio < ratio && ratio < l.max_ratio;

    bool angle_ok = light.tilt_angle < l.max_angle;

    bool is_light = ratio_ok && angle_ok;

    return is_light;
}

std::vector<Armor> Detector::matchLights(const std::vector<Light> & lights)
{
    std::vector<Armor> armors;

    // Loop all the pairing of lights
    for (auto light_1 = lights.begin(); light_1 != lights.end(); light_1++) {
        for (auto light_2 = light_1 + 1; light_2 != lights.end(); light_2++) {
            if (light_1->color != detect_color || light_2->color != detect_color) continue;

            if (containLight(*light_1, *light_2, lights)) {
                continue;
            }

            auto type = isArmor(*light_1, *light_2);
            if (type != ArmorType::INVALID) {
                auto armor = Armor(*light_1, *light_2);
                armor.type = type;
                armors.emplace_back(armor);
            }
        }
    }

    return armors;
}

// Check if there is another light in the boundingRect formed by the 2 lights
bool Detector::containLight(
    const Light & light_1, const Light & light_2, const std::vector<Light> & lights)
{
    auto points = std::vector<cv::Point2f>{light_1.top, light_1.bottom, light_2.top, light_2.bottom};
    auto bounding_rect = cv::boundingRect(points);

    for (const auto & test_light : lights) {
        if (test_light.center == light_1.center || test_light.center == light_2.center) continue;

        if (
            bounding_rect.contains(test_light.top) || bounding_rect.contains(test_light.bottom) ||
            bounding_rect.contains(test_light.center)) {
            return true;
        }
    }

    return false;
}

ArmorType Detector::isArmor(const Light & light_1, const Light & light_2)
{
    // Ratio of the length of 2 lights (short side / long side)
    float light_length_ratio = light_1.length < light_2.length ? light_1.length / light_2.length
                                                               : light_2.length / light_1.length;
    bool light_ratio_ok = light_length_ratio > a.min_light_ratio;

    // Distance between the center of 2 lights (unit : light length)
    float avg_light_length = (light_1.length + light_2.length) / 2;
    float center_distance = cv::norm(light_1.center - light_2.center) / avg_light_length;
    bool center_distance_ok = (a.min_small_center_distance <= center_distance &&
                               center_distance < a.max_small_center_distance) ||
                              (a.min_large_center_distance <= center_distance &&
                               center_distance < a.max_large_center_distance);

    // Angle of light center connection
    cv::Point2f diff = light_1.center - light_2.center;
    float angle = std::abs(std::atan(diff.y / diff.x)) / CV_PI * 180;
    bool angle_ok = angle < a.max_angle;

    bool is_armor = light_ratio_ok && center_distance_ok && angle_ok;

    // Judge armor type
    ArmorType type;
    if (is_armor) {
        type = center_distance > a.min_large_center_distance ? ArmorType::LARGE : ArmorType::SMALL;
    } else {
        type = ArmorType::INVALID;
    }

    return type;
}

// ============================================================================
// NumberClassifier (number_classifier.cpp parity)
// ============================================================================

NumberClassifier::NumberClassifier(
    const std::string & model_path, const std::string & label_path, const double thre,
    const std::vector<std::string> & ignore_classes)
: threshold(thre), ignore_classes_(ignore_classes)
{
    net_ = cv::dnn::readNetFromONNX(model_path);

    std::ifstream label_file(label_path);
    std::string line;
    while (std::getline(label_file, line)) {
        class_names_.push_back(line);
    }

    if (class_names_.empty())
        throw std::runtime_error("NumberClassifier: empty label file '" + label_path + "'");
}

void NumberClassifier::extractNumbers(const cv::Mat & src, std::vector<Armor> & armors)
{
    // Light length in image
    const int light_length = 12;
    // Image size after warp
    const int warp_height = 28;
    const int small_armor_width = 32;
    const int large_armor_width = 54;
    // Number ROI size
    const cv::Size roi_size(20, 28);

    for (auto & armor : armors) {
        // Warp perspective transform
        cv::Point2f lights_vertices[4] = {
            armor.left_light.bottom, armor.left_light.top, armor.right_light.top,
            armor.right_light.bottom};

        const int top_light_y = (warp_height - light_length) / 2 - 1;
        const int bottom_light_y = top_light_y + light_length;
        const int warp_width =
            armor.type == ArmorType::SMALL ? small_armor_width : large_armor_width;
        cv::Point2f target_vertices[4] = {
            cv::Point(0, bottom_light_y),
            cv::Point(0, top_light_y),
            cv::Point(warp_width - 1, top_light_y),
            cv::Point(warp_width - 1, bottom_light_y),
        };
        cv::Mat number_image;
        auto rotation_matrix = cv::getPerspectiveTransform(lights_vertices, target_vertices);
        cv::warpPerspective(src, number_image, rotation_matrix, cv::Size(warp_width, warp_height));

        // Get ROI
        number_image =
            number_image(cv::Rect(cv::Point((warp_width - roi_size.width) / 2, 0), roi_size));

        // Binarize
        cv::cvtColor(number_image, number_image, cv::COLOR_RGB2GRAY);
        cv::threshold(number_image, number_image, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);

        armor.number_img = number_image;
    }
}

void NumberClassifier::classify(std::vector<Armor> & armors)
{
    for (auto & armor : armors) {
        cv::Mat image = armor.number_img.clone();

        // Normalize
        image = image / 255.0;

        // Create blob from image
        cv::Mat blob;
        cv::dnn::blobFromImage(image, blob);

        // Set the input blob for the neural network
        net_.setInput(blob);
        // Forward pass the image blob through the model
        cv::Mat outputs = net_.forward();

        // Do softmax
        float max_prob = *std::max_element(outputs.begin<float>(), outputs.end<float>());
        cv::Mat softmax_prob;
        cv::exp(outputs - max_prob, softmax_prob);
        float sum = static_cast<float>(cv::sum(softmax_prob)[0]);
        softmax_prob /= sum;

        double confidence;
        cv::Point class_id_point;
        minMaxLoc(softmax_prob.reshape(1, 1), nullptr, &confidence, nullptr, &class_id_point);
        int label_id = class_id_point.x;

        armor.confidence = confidence;
        armor.number = class_names_[label_id];

        std::stringstream result_ss;
        result_ss << armor.number << ": " << std::fixed << std::setprecision(1)
                  << armor.confidence * 100.0 << "%";
        armor.classfication_result = result_ss.str();
    }

    armors.erase(
        std::remove_if(
            armors.begin(), armors.end(),
            [this](const Armor & armor) {
                if (armor.confidence < threshold) {
                    return true;
                }

                for (const auto & ignore_class : ignore_classes_) {
                    if (armor.number == ignore_class) {
                        return true;
                    }
                }

                bool mismatch_armor_type = false;
                if (armor.type == ArmorType::LARGE) {
                    mismatch_armor_type =
                        armor.number == "outpost" || armor.number == "2" || armor.number == "guard";
                } else if (armor.type == ArmorType::SMALL) {
                    mismatch_armor_type = armor.number == "1" || armor.number == "base";
                }
                return mismatch_armor_type;
            }),
        armors.end());
}

// ============================================================================
// LightCornerCorrector (light_corner_corrector.cpp parity)
// ============================================================================

void LightCornerCorrector::correctCorners(Armor & armor, const cv::Mat & gray_img)
{
    // If the width of the light is too small, the correction is not performed
    constexpr int PASS_OPTIMIZE_WIDTH = 3;

    if (armor.left_light.width > PASS_OPTIMIZE_WIDTH) {
        // Find the symmetry axis of the light
        SymmetryAxis left_axis = findSymmetryAxis(gray_img, armor.left_light);
        armor.left_light.center = left_axis.centroid;
        armor.left_light.axis = left_axis.direction;
        // Find the corner of the light
        if (cv::Point2f t = findCorner(gray_img, armor.left_light, left_axis, "top"); t.x > 0) {
            armor.left_light.top = t;
        }
        if (cv::Point2f b = findCorner(gray_img, armor.left_light, left_axis, "bottom"); b.x > 0) {
            armor.left_light.bottom = b;
        }
    }

    if (armor.right_light.width > PASS_OPTIMIZE_WIDTH) {
        // Find the symmetry axis of the light
        SymmetryAxis right_axis = findSymmetryAxis(gray_img, armor.right_light);
        armor.right_light.center = right_axis.centroid;
        armor.right_light.axis = right_axis.direction;
        // Find the corner of the light
        if (cv::Point2f t = findCorner(gray_img, armor.right_light, right_axis, "top"); t.x > 0) {
            armor.right_light.top = t;
        }
        if (cv::Point2f b = findCorner(gray_img, armor.right_light, right_axis, "bottom"); b.x > 0) {
            armor.right_light.bottom = b;
        }
    }
}

SymmetryAxis LightCornerCorrector::findSymmetryAxis(const cv::Mat & gray_img, const Light & light)
{
    constexpr float MAX_BRIGHTNESS = 25;
    constexpr float SCALE = 0.07;

    // Scale the bounding box
    cv::Rect light_box = light.boundingRect();
    light_box.x -= light_box.width * SCALE;
    light_box.y -= light_box.height * SCALE;
    light_box.width += light_box.width * SCALE * 2;
    light_box.height += light_box.height * SCALE * 2;

    // Check boundary
    light_box.x = std::max(light_box.x, 0);
    light_box.x = std::min(light_box.x, gray_img.cols - 1);
    light_box.y = std::max(light_box.y, 0);
    light_box.y = std::min(light_box.y, gray_img.rows - 1);
    light_box.width = std::min(light_box.width, gray_img.cols - light_box.x);
    light_box.height = std::min(light_box.height, gray_img.rows - light_box.y);

    // Get normalized light image
    cv::Mat roi = gray_img(light_box);
    float mean_val = cv::mean(roi)[0];
    roi.convertTo(roi, CV_32F);
    cv::normalize(roi, roi, 0, MAX_BRIGHTNESS, cv::NORM_MINMAX);

    // Calculate the centroid
    cv::Moments moments = cv::moments(roi, false);
    cv::Point2f centroid = cv::Point2f(moments.m10 / moments.m00, moments.m01 / moments.m00) +
                           cv::Point2f(light_box.x, light_box.y);

    // Initialize the PointCloud
    std::vector<cv::Point2f> points;
    for (int i = 0; i < roi.rows; i++) {
        for (int j = 0; j < roi.cols; j++) {
            for (int k = 0; k < std::round(roi.at<float>(i, j)); k++) {
                points.emplace_back(cv::Point2f(j, i));
            }
        }
    }
    cv::Mat points_mat = cv::Mat(points).reshape(1);

    // PCA (Principal Component Analysis)
    auto pca = cv::PCA(points_mat, cv::Mat(), cv::PCA::DATA_AS_ROW);

    // Get the symmetry axis
    cv::Point2f axis =
        cv::Point2f(pca.eigenvectors.at<float>(0, 0), pca.eigenvectors.at<float>(0, 1));

    // Normalize the axis
    axis = axis / cv::norm(axis);

    if (axis.y > 0) {
        axis = -axis;
    }

    return SymmetryAxis{.centroid = centroid, .direction = axis, .mean_val = mean_val};
}

cv::Point2f LightCornerCorrector::findCorner(
    const cv::Mat & gray_img, const Light & light, const SymmetryAxis & axis,
    const std::string & order)
{
    constexpr float START = 0.8 / 2;
    constexpr float END = 1.2 / 2;

    auto inImage = [&gray_img](const cv::Point & point) -> bool {
        return point.x >= 0 && point.x < gray_img.cols && point.y >= 0 && point.y < gray_img.rows;
    };

    auto distance = [](float x0, float y0, float x1, float y1) -> float {
        return std::sqrt((x0 - x1) * (x0 - x1) + (y0 - y1) * (y0 - y1));
    };

    int oper = order == "top" ? 1 : -1;
    float L = light.length;
    float dx = axis.direction.x * oper;
    float dy = axis.direction.y * oper;

    std::vector<cv::Point2f> candidates;

    // Select multiple corner candidates and take the average as the final corner
    int n = light.width - 2;
    int half_n = std::round(n / 2);
    for (int i = -half_n; i <= half_n; i++) {
        float x0 = axis.centroid.x + L * START * dx + i;
        float y0 = axis.centroid.y + L * START * dy;

        cv::Point2f prev = cv::Point2f(x0, y0);
        cv::Point2f corner = cv::Point2f(x0, y0);
        float max_brightness_diff = 0;
        bool has_corner = false;
        // Search along the symmetry axis to find the corner that has the maximum brightness difference
        for (float x = x0 + dx, y = y0 + dy; distance(x, y, x0, y0) < L * (END - START);
             x += dx, y += dy) {
            cv::Point2f cur = cv::Point2f(x, y);
            if (!inImage(cv::Point(cur))) {
                break;
            }

            float brightness_diff = gray_img.at<uchar>(prev) - gray_img.at<uchar>(cur);
            if (brightness_diff > max_brightness_diff && gray_img.at<uchar>(prev) > axis.mean_val) {
                max_brightness_diff = brightness_diff;
                corner = prev;
                has_corner = true;
            }

            prev = cur;
        }

        if (has_corner) {
            candidates.emplace_back(corner);
        }
    }
    if (!candidates.empty()) {
        cv::Point2f result = std::accumulate(candidates.begin(), candidates.end(), cv::Point2f(0, 0));
        return result / static_cast<float>(candidates.size());
    }

    return cv::Point2f(-1, -1);
}

// ============================================================================
// PnPSolver (pnp_solver.cpp parity)
// ============================================================================

PnPSolver::PnPSolver(
    const std::array<double, 9> & camera_matrix, const std::vector<double> & dist_coeffs)
: camera_matrix_(cv::Mat(3, 3, CV_64F, const_cast<double *>(camera_matrix.data())).clone()),
  dist_coeffs_(cv::Mat::zeros(1, 5, CV_64F))
{
    // distortion: 5 declared slots, filled from the provided vector (the
    // source assumed exactly 5 coefficients; shorter vectors pad with zero)
    double * d = dist_coeffs_.ptr<double>();
    for (size_t i = 0; i < 5 && i < dist_coeffs.size(); ++i) d[i] = dist_coeffs[i];

    // Unit: m
    constexpr double small_half_y = SMALL_ARMOR_WIDTH / 2.0 / 1000.0;
    constexpr double small_half_z = SMALL_ARMOR_HEIGHT / 2.0 / 1000.0;
    constexpr double large_half_y = LARGE_ARMOR_WIDTH / 2.0 / 1000.0;
    constexpr double large_half_z = LARGE_ARMOR_HEIGHT / 2.0 / 1000.0;

    // Start from bottom left in clockwise order
    // Model coordinate: x forward, y left, z up
    small_armor_points_.emplace_back(cv::Point3f(0, small_half_y, -small_half_z));
    small_armor_points_.emplace_back(cv::Point3f(0, small_half_y, small_half_z));
    small_armor_points_.emplace_back(cv::Point3f(0, -small_half_y, small_half_z));
    small_armor_points_.emplace_back(cv::Point3f(0, -small_half_y, -small_half_z));

    large_armor_points_.emplace_back(cv::Point3f(0, large_half_y, -large_half_z));
    large_armor_points_.emplace_back(cv::Point3f(0, large_half_y, large_half_z));
    large_armor_points_.emplace_back(cv::Point3f(0, -large_half_y, large_half_z));
    large_armor_points_.emplace_back(cv::Point3f(0, -large_half_y, -large_half_z));
}

bool PnPSolver::solvePnP(const Armor & armor, cv::Mat & rvec, cv::Mat & tvec)
{
    std::vector<cv::Point2f> image_armor_points;

    // Fill in image points
    image_armor_points.emplace_back(armor.left_light.bottom);
    image_armor_points.emplace_back(armor.left_light.top);
    image_armor_points.emplace_back(armor.right_light.top);
    image_armor_points.emplace_back(armor.right_light.bottom);

    // Solve pnp
    auto object_points = armor.type == ArmorType::SMALL ? small_armor_points_ : large_armor_points_;
    return cv::solvePnP(
        object_points, image_armor_points, camera_matrix_, dist_coeffs_, rvec, tvec, false,
        cv::SOLVEPNP_IPPE);
}

float PnPSolver::calculateDistanceToCenter(const cv::Point2f & image_point) const
{
    float cx = camera_matrix_.at<double>(0, 2);
    float cy = camera_matrix_.at<double>(1, 2);
    return cv::norm(image_point - cv::Point2f(cx, cy));
}

// ============================================================================
// framework packing seam
// ============================================================================

std::vector<NNArmorInfo> packClassicArmorInfos(
    const std::vector<Armor> & armors, int detect_color)
{
    // kArmorClassNames (type/ArmorClass.hpp) is the canonical id table shared
    // with ThunderDetector / TrackerManager ("guard"=0, "1"=1 ... "base"=7, "base_big"=8).

    std::vector<NNArmorInfo> infos;
    infos.reserve(armors.size());

    for (const Armor & armor : armors) {
        int num = -1;
        for (int i = 0; i < kArmorClassCount; ++i) {
            if (armor.number == kArmorClassNames[i]) {
                num = i;
                break;
            }
        }
        if (num < 0)
            continue;  // label outside the canonical table — skip (parity: the
                       // tracker drops unknown ids too)

        NNArmorInfo info;
        // Tracker ArmorPnPSolver consumes the front-detector keypoint order
        // TL, BL, BR, TR (armor_solver.hpp) — classic corners map onto it as:
        //   TL=left.top, BL=left.bottom, BR=right.bottom, TR=right.top
        info.end_points.reserve(4);
        info.end_points.emplace_back(armor.left_light.top.x, armor.left_light.top.y);
        info.end_points.emplace_back(armor.left_light.bottom.x, armor.left_light.bottom.y);
        info.end_points.emplace_back(armor.right_light.bottom.x, armor.right_light.bottom.y);
        info.end_points.emplace_back(armor.right_light.top.x, armor.right_light.top.y);
        info.size = armor.type == ArmorType::LARGE ? 1 : 0;
        info.num = num;
        info.nn_color = detect_color == RED ? NNArmorInfo::NNColor::Red : NNArmorInfo::NNColor::Blue;
        infos.push_back(std::move(info));
    }
    return infos;
}

}  // namespace rm_auto_aim
