// T10 — Classic OpenCV detector (rm_vision armor_detector port) tests.
//
// Covers (plan task 10 acceptance criteria):
//   1) synthetic light-bar image (a pair of bright rectangles, hexagonal so
//      the CHAIN_APPROX_SIMPLE contour keeps >=5 points) -> findLights finds
//      2 lights of the drawn color -> matchLights yields exactly 1 SMALL armor
//   2) detect-color filter: blue detect_color on red bars -> 0 armors
//   3) containLight occlusion: a third light between the pair -> 0 armors
//   4) real mlp.onnx loaded via cv::dnn on CPU + one forward pass
//      (GTEST_SKIP when the model is absent); label.txt has 9 classes
//   5) PnPSolver IPPE: projected small-armor corners -> distance recovered
//   6) LightCornerCorrector PCA: corners stay on the bar (no NaN drift)
//   7) packClassicArmorInfos: label->num table, size, nn_color, and the
//      TL,BL,BR,TR end_points order consumed by TrackerManager
//   8) assembly smoke (rewire/restore of config/runtime_config.json, smoke.sh
//      technique): a list with ClassicDetector REPLACING ThunderDetector starts,
//      passes Context network validation and loads the classifier;
//   9) negative: ThunderDetector + ClassicDetector in the SAME list -> Context
//      network validation rejects the duplicate image_front consumer and the
//      app exits non-zero.
#include <gtest/gtest.h>

#include <sys/wait.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "classic_detector.hpp"
#include "common/paths.hpp"

namespace
{

namespace fs = std::filesystem;

// --- shared fixtures ---------------------------------------------------------

rm_auto_aim::Detector makeDetector(int detect_color)
{
    // Values == config/plugins/ClassicDetector.json (node_params.yaml
    // /armor_detector overrides + source code defaults).
    rm_auto_aim::Detector::LightParams l{.min_ratio = 0.1, .max_ratio = 0.4, .max_angle = 40.0};
    rm_auto_aim::Detector::ArmorParams a{
        .min_light_ratio = 0.8,
        .min_small_center_distance = 0.8,
        .max_small_center_distance = 3.2,
        .min_large_center_distance = 3.2,
        .max_large_center_distance = 5.5,
        .max_angle = 35.0};
    return rm_auto_aim::Detector(80, detect_color, l, a);
}

// One bright vertical light bar. Drawn as a slightly bowed hexagon (6 contour
// vertices): findLights skips contours with < 5 points, and CHAIN_APPROX_SIMPLE
// collapses a perfect rectangle to 4.
void drawLightBar(
    cv::Mat & img, float cx, float y0, float y1, float width, const cv::Scalar & rgb)
{
    const float x0 = cx - width / 2.0f;
    const float x1 = cx + width / 2.0f;
    const float ym = (y0 + y1) / 2.0f;
    const std::vector<cv::Point> vertices{
        cv::Point(cvRound(x0), cvRound(y0 + 1)),
        cv::Point(cvRound(x0 + 1), cvRound(ym)),
        cv::Point(cvRound(x0), cvRound(y1 - 1)),
        cv::Point(cvRound(x1), cvRound(y1 - 1)),
        cv::Point(cvRound(x1 - 1), cvRound(ym)),
        cv::Point(cvRound(x1), cvRound(y0 + 1)),
    };
    cv::fillConvexPoly(img, vertices, rgb);
}

cv::Mat makeTwoRedBarsImage()
{
    // length 120, width 20 -> ratio 1/6 in (0.1, 0.4); centers 160 px apart ->
    // center_distance 1.33 in [0.8, 3.2) -> one SMALL armor. RGB channel 0 red.
    cv::Mat img(480, 640, CV_8UC3, cv::Scalar::all(0));
    drawLightBar(img, 200, 140, 260, 20, cv::Scalar(200, 30, 30));
    drawLightBar(img, 360, 140, 260, 20, cv::Scalar(200, 30, 30));
    return img;
}

// --- 1) findLights / matchLights: 1 armor from a pair of bright rectangles ---

TEST(ClassicDetector, FindLightsTwoBarsMatchOneArmor)
{
    auto detector = makeDetector(rm_auto_aim::RED);
    const cv::Mat img = makeTwoRedBarsImage();

    const cv::Mat binary = detector.preprocessImage(img);
    ASSERT_FALSE(binary.empty());

    const std::vector<rm_auto_aim::Light> lights = detector.findLights(img, binary);
    ASSERT_EQ(lights.size(), 2u);
    for (const auto & light : lights)
        EXPECT_EQ(light.color, rm_auto_aim::RED);

    const std::vector<rm_auto_aim::Armor> armors = detector.matchLights(lights);
    ASSERT_EQ(armors.size(), 1u);
    EXPECT_EQ(armors[0].type, rm_auto_aim::ArmorType::SMALL);
    EXPECT_LT(armors[0].left_light.center.x, armors[0].right_light.center.x);
    // end_points contract corners live on the drawn bars (x in [190, 210] and
    // [350, 370]).
    EXPECT_NEAR(armors[0].left_light.center.x, 200.0, 3.0);
    EXPECT_NEAR(armors[0].right_light.center.x, 360.0, 3.0);
}

// --- 2) detect-color filter ----------------------------------------------------

TEST(ClassicDetector, WrongDetectColorYieldsNoArmor)
{
    auto detector = makeDetector(rm_auto_aim::BLUE);  // enemy color = blue
    const cv::Mat img = makeTwoRedBarsImage();        // bars are red

    const std::vector<rm_auto_aim::Light> lights = detector.findLights(img, detector.preprocessImage(img));
    ASSERT_EQ(lights.size(), 2u);  // geometry still passes; color vote = RED
    EXPECT_EQ(detector.matchLights(lights).size(), 0u);
}

// --- 3) containLight occlusion --------------------------------------------------

TEST(ClassicDetector, ThirdLightBetweenPairBlocksMatch)
{
    cv::Mat img(480, 640, CV_8UC3, cv::Scalar::all(0));
    drawLightBar(img, 200, 140, 260, 20, cv::Scalar(200, 30, 30));
    drawLightBar(img, 280, 180, 240, 12, cv::Scalar(200, 30, 30));  // between, shorter
    drawLightBar(img, 360, 140, 260, 20, cv::Scalar(200, 30, 30));

    auto detector = makeDetector(rm_auto_aim::RED);
    const std::vector<rm_auto_aim::Light> lights = detector.findLights(img, detector.preprocessImage(img));
    ASSERT_EQ(lights.size(), 3u);

    // The outer pair is rejected by containLight; the mixed-length pairs by
    // the min_light_ratio filter -> no armor at all.
    EXPECT_EQ(detector.matchLights(lights).size(), 0u);
}

// --- 4) real mlp.onnx classifier load (CPU) -------------------------------------

TEST(ClassicDetector, MlpOnnxLoadsAndForwardsOnCpu)
{
    const fs::path root = common::executableRoot();
    const fs::path model = root / "output" / "models" / "mlp.onnx";
    const fs::path label = root / "output" / "models" / "label.txt";
    if (!fs::exists(model) || !fs::exists(label))
        GTEST_SKIP() << "mlp.onnx/label.txt not deployed, skipping real-model load test";

    std::vector<std::string> label_lines;
    {
        std::ifstream f(label);
        std::string line;
        while (std::getline(f, line))
            if (!line.empty())
                label_lines.push_back(line);
    }
    ASSERT_EQ(label_lines.size(), 9u);  // 1 2 3 4 5 outpost guard base negative

    rm_auto_aim::NumberClassifier classifier(model.string(), label.string(), 0.8, {"negative"});
    EXPECT_DOUBLE_EQ(classifier.threshold, 0.8);

    // One synthetic 20x28 number ROI (the classifier's only input shape).
    std::vector<rm_auto_aim::Armor> armors(1);
    armors[0].type = rm_auto_aim::ArmorType::SMALL;
    armors[0].number_img = cv::Mat(28, 20, CV_8UC1, cv::Scalar::all(0));
    cv::rectangle(armors[0].number_img, cv::Rect(6, 6, 8, 16), cv::Scalar::all(255), -1);

    ASSERT_NO_THROW(classifier.classify(armors));
    // Whatever the MLP decides: either the armor is erased (below-threshold /
    // "negative") or it survives with a valid confidence and a known label.
    if (!armors.empty()) {
        EXPECT_GE(armors[0].confidence, 0.8);
        EXPECT_NE(armors[0].number, "negative");
        bool known_label = false;
        for (const auto & name : label_lines)
            known_label = known_label || armors[0].number == name;
        EXPECT_TRUE(known_label);
    }
}

// --- 5) PnPSolver IPPE seam -------------------------------------------------------

TEST(ClassicDetector, PnpSolverRecoversDistance)
{
    const std::array<double, 9> k = {800, 0, 320, 0, 800, 240, 0, 0, 1};
    const std::vector<double> d = {0, 0, 0, 0, 0};
    rm_auto_aim::PnPSolver solver(k, d);

    // Project the solver's own small-armor 3D points with a 20 deg yaw.
    const double yaw = 20.0 * CV_PI / 180.0;
    cv::Mat rvec = (cv::Mat_<double>(3, 1) << 0, yaw, 0);
    cv::Mat tvec = (cv::Mat_<double>(3, 1) << 0, 0, 5.0);
    const cv::Mat k_mat(3, 3, CV_64F, const_cast<double *>(k.data()));
    const cv::Mat d_mat(1, 5, CV_64F, cv::Scalar::all(0));

    // small_armor_points_ order: bottom-left, top-left, top-right, bottom-right
    const double hy = 135.0 / 2 / 1000.0, hz = 55.0 / 2 / 1000.0;
    const std::vector<cv::Point3f> object_points{
        cv::Point3f(0, hy, -hz), cv::Point3f(0, hy, hz), cv::Point3f(0, -hy, hz),
        cv::Point3f(0, -hy, -hz)};
    std::vector<cv::Point2f> projected;
    cv::projectPoints(object_points, rvec, tvec, k_mat, d_mat, projected);

    rm_auto_aim::Armor armor;
    armor.type = rm_auto_aim::ArmorType::SMALL;
    armor.left_light.top = projected[1];
    armor.left_light.bottom = projected[0];
    armor.right_light.top = projected[2];
    armor.right_light.bottom = projected[3];

    cv::Mat rvec_out, tvec_out;
    ASSERT_TRUE(solver.solvePnP(armor, rvec_out, tvec_out));
    EXPECT_NEAR(tvec_out.at<double>(0), 0.0, 0.05);
    EXPECT_NEAR(tvec_out.at<double>(1), 0.0, 0.05);
    EXPECT_NEAR(tvec_out.at<double>(2), 5.0, 0.05);
}

// --- 6) PCA corner corrector --------------------------------------------------------

TEST(ClassicDetector, PcaCorrectorKeepsCornersOnBar)
{
    cv::Mat img(480, 640, CV_8UC3, cv::Scalar::all(0));
    drawLightBar(img, 200, 140, 260, 20, cv::Scalar(200, 30, 30));
    drawLightBar(img, 360, 140, 260, 20, cv::Scalar(200, 30, 30));

    auto detector = makeDetector(rm_auto_aim::RED);
    const std::vector<rm_auto_aim::Light> lights = detector.findLights(img, detector.preprocessImage(img));
    ASSERT_EQ(lights.size(), 2u);

    rm_auto_aim::Armor armor(lights[0], lights[1]);
    armor.type = rm_auto_aim::ArmorType::SMALL;
    ASSERT_GT(armor.left_light.width, 3.0);  // PCA path is active (source gate)
    ASSERT_GT(armor.right_light.width, 3.0);

    rm_auto_aim::LightCornerCorrector corrector;
    cv::Mat gray;
    cv::cvtColor(img, gray, cv::COLOR_RGB2GRAY);
    ASSERT_NO_THROW(corrector.correctCorners(armor, gray));

    // Corrected corners must stay finite and near the drawn bar span.
    for (const cv::Point2f * pt : {&armor.left_light.top, &armor.left_light.bottom,
                                   &armor.right_light.top, &armor.right_light.bottom}) {
        EXPECT_TRUE(std::isfinite(pt->x));
        EXPECT_TRUE(std::isfinite(pt->y));
        EXPECT_GT(pt->y, 120.0f);
        EXPECT_LT(pt->y, 280.0f);
    }
}

// --- 7) framework packing seam --------------------------------------------------------

TEST(ClassicDetector, PackArmorInfosMappingAndOrder)
{
    auto build = [](const char * number, rm_auto_aim::ArmorType type) {
        rm_auto_aim::Light left, right;
        left.top = cv::Point2f(10, 20);
        left.bottom = cv::Point2f(10, 120);
        left.center = cv::Point2f(10, 70);
        right.top = cv::Point2f(110, 20);
        right.bottom = cv::Point2f(110, 120);
        right.center = cv::Point2f(110, 70);
        rm_auto_aim::Armor armor(left, right);
        armor.type = type;
        armor.number = number;
        return armor;
    };

    std::vector<rm_auto_aim::Armor> armors{
        build("2", rm_auto_aim::ArmorType::SMALL),
        build("guard", rm_auto_aim::ArmorType::SMALL),
        build("base", rm_auto_aim::ArmorType::LARGE),
        build("negative", rm_auto_aim::ArmorType::SMALL),  // no table entry -> skipped
    };

    const std::vector<NNArmorInfo> infos = rm_auto_aim::packClassicArmorInfos(armors, rm_auto_aim::RED);
    ASSERT_EQ(infos.size(), 3u);

    // kArmorClassNames indices (type/ArmorClass.hpp): guard=0, "1"=1 ... "5"=5, outpost=6, base=7
    EXPECT_EQ(infos[0].num, 2);
    EXPECT_EQ(infos[0].size, 0);
    EXPECT_EQ(infos[1].num, 0);
    EXPECT_EQ(infos[2].num, 7);
    EXPECT_EQ(infos[2].size, 1);  // LARGE -> 1

    // nn_color = detect/enemy color (all matched lights passed the vote).
    for (const auto & info : infos)
        EXPECT_EQ(info.nn_color, NNArmorInfo::NNColor::Red);

    // end_points order consumed by TrackerManager: TL, BL, BR, TR.
    ASSERT_EQ(infos[0].end_points.size(), 4u);
    EXPECT_DOUBLE_EQ(infos[0].end_points[0].x, 10);   // TL = left.top
    EXPECT_DOUBLE_EQ(infos[0].end_points[0].y, 20);
    EXPECT_DOUBLE_EQ(infos[0].end_points[1].y, 120);  // BL = left.bottom
    EXPECT_DOUBLE_EQ(infos[0].end_points[2].x, 110);  // BR = right.bottom
    EXPECT_DOUBLE_EQ(infos[0].end_points[2].y, 120);
    EXPECT_DOUBLE_EQ(infos[0].end_points[3].y, 20);   // TR = right.top

    // Blue enemy color flips nn_color.
    const std::vector<NNArmorInfo> blue_infos =
        rm_auto_aim::packClassicArmorInfos({armors[0]}, rm_auto_aim::BLUE);
    ASSERT_EQ(blue_infos.size(), 1u);
    EXPECT_EQ(blue_infos[0].nn_color, NNArmorInfo::NNColor::Blue);
}

// --- 8/9) assembly mutual-exclusion smoke (rewire + restore) --------------------------

namespace
{

bool fileExists(const fs::path & p) { return fs::exists(p); }

std::string readFile(const std::string & path)
{
    std::ifstream f(path, std::ios::binary);
    std::stringstream buffer;
    buffer << f.rdbuf();
    return buffer.str();
}

// RAII: keeps config/runtime_config.json intact across the smoke runs even
// when assertions fail (same rewired/restored discipline as scripts/smoke.sh).
// The path is resolved executable-relative (ctest runs from build/).
class RuntimeConfigGuard
{
public:
    RuntimeConfigGuard()
        : path_(common::executableRoot() / "config" / "runtime_config.json"),
          original_(readFile(path_.string()))
    {
    }
    ~RuntimeConfigGuard() { restore(); }

    void write(const std::string & content) const
    {
        std::ofstream f(path_, std::ios::binary | std::ios::trunc);
        f << content;
    }
    void restore() const
    {
        std::ofstream f(path_, std::ios::binary | std::ios::trunc);
        f << original_;
    }
    [[nodiscard]] const std::string & original() const { return original_; }

private:
    fs::path path_;
    std::string original_;
};

std::string pluginEntry(const std::string & name, const std::string & library,
                        const std::string & attach_to = "")
{
    std::string entry = "        {\n            \"name\": \"" + name +
                        "\",\n            \"library\": \"" + library + "\"";
    if (!attach_to.empty())
        entry += ",\n            \"AttachTo\": \"" + attach_to + "\"";
    entry += "\n        }";
    return entry;
}

// runtime_config.json with one custom list: ReceiveDecoder + CameraManager +
// `detector_entries` (front detector slot, AttachTo CameraManager) + the
// debug_armor tail. `list_name` becomes loading_plugin_list.
std::string makeSmokeConfig(const std::string & list_name, const std::string & detector_entries)
{
    std::string config =
        "{\n"
        "    \"visualize\": 0,\n"
        "    \"loading_plugin_list\": \"" + list_name + "\",\n"
        "    \"" + list_name + "\": [\n";
    config += pluginEntry("ReceiveDecoder", "libreceive_decoder_plugin_lib.so") + ",\n";
    config += pluginEntry("CameraManager", "libsingle_camera_manager_plugin_lib.so") + ",\n";
    config += detector_entries + ",\n";
    config += pluginEntry("TrackerManager", "libtracker_manager_plugin_lib.so") + ",\n";
    config += pluginEntry("PlannerControl", "libfire_control_system_plugin_lib.so") + ",\n";
    config += pluginEntry("SendEncoder", "libsend_encoder_plugin_lib.so", "PlannerControl") + "\n";
    config += "    ]\n}\n";
    return config;
}

// Runs `timeout <secs> ./output/app` from the repo root, capturing the merged
// log. Returns the shell exit code (124 = timeout kill, the healthy smoke).
int runApp(const fs::path & repo_root, int seconds, const std::string & log_name,
           std::string & log_out)
{
    const fs::path log_path = "/tmp/" + log_name;
    const std::string cmd =
        "cd '" + repo_root.string() + "' && timeout " + std::to_string(seconds) +
        " ./output/app > '" + log_path.string() + "' 2>&1";
    const int rc = std::system(cmd.c_str());
    std::ifstream f(log_path);
    std::stringstream buffer;
    buffer << f.rdbuf();
    log_out = buffer.str();
    if (WIFEXITED(rc))
        return WEXITSTATUS(rc);
    return -1;
}

}  // namespace

TEST(ClassicDetector, AssemblySwapInStartsAndPassesNetworkValidation)
{
    const fs::path root = common::executableRoot();
    const std::vector<fs::path> required{
        root / "output" / "app", root / "output" / "libNNdetect_lib.so",
        root / "config" / "runtime_config.json", root / "config" / "plugins" / "ClassicDetector.json"};
    if (std::any_of(required.begin(), required.end(), [](const auto & p) { return !fileExists(p); }))
        GTEST_SKIP() << "app/plugins not built, skipping assembly smoke";

    RuntimeConfigGuard guard;
    // ClassicDetector REPLACING ThunderDetector in the debug_armor chain.
    guard.write(makeSmokeConfig(
        "classic_smoke", pluginEntry("ClassicDetector", "libNNdetect_lib.so", "CameraManager")));

    std::string log;
    const int rc = runApp(root, 10, "t10_classic_smoke.log", log);

    // timeout kill (124) == app stayed alive the whole window
    ASSERT_EQ(rc, 124) << "app exit code " << rc << "; log tail:\n"
                       << log.substr(log.size() > 3000 ? log.size() - 3000 : 0);

    EXPECT_NE(log.find("context构建完成"), std::string::npos);  // network validation passed
    EXPECT_NE(log.find("[ClassicDetector] declare OK"), std::string::npos);
    EXPECT_NE(log.find("[ClassicDetector] classifier loaded"), std::string::npos);
    EXPECT_EQ(log.find("FATAL"), std::string::npos);

    // configs restored bit-for-bit
    guard.restore();
    EXPECT_EQ(readFile((root / "config" / "runtime_config.json").string()), guard.original());
}

TEST(ClassicDetector, DualDetectorSameListFailsNetworkValidation)
{
    const fs::path root = common::executableRoot();
    if (!fileExists(root / "output" / "app") || !fileExists(root / "output" / "libNNdetect_lib.so"))
        GTEST_SKIP() << "app/plugins not built, skipping negative assembly smoke";

    RuntimeConfigGuard guard;
    // The FORBIDDEN assembly: both front detectors in one list. Both declare
    // input on image_front -> duplicate LatestBuffer consumer.
    const std::string dual_entries =
        pluginEntry("ClassicDetector", "libNNdetect_lib.so", "CameraManager") + ",\n" +
        pluginEntry("ThunderDetector", "libNNdetect_lib.so", "CameraManager");
    guard.write(makeSmokeConfig("classic_conflict", dual_entries));

    std::string log;
    const int rc = runApp(root, 10, "t10_classic_conflict.log", log);

    // Startup must abort: non-zero, and NOT the healthy 124 timeout kill.
    EXPECT_NE(rc, 0);
    EXPECT_NE(rc, 124) << "app survived with two front detectors";
    EXPECT_NE(log.find("at most one consumer"), std::string::npos)
        << "Context duplicate-consumer error missing; log:\n"
        << log.substr(log.size() > 3000 ? log.size() - 3000 : 0);
    // configs restored bit-for-bit
    guard.restore();
    EXPECT_EQ(readFile((root / "config" / "runtime_config.json").string()), guard.original());
}

}  // namespace
