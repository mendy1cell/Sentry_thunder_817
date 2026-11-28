// Task T4 acceptance test: camera plugin JSON files parse into the HikCamera
// parameter structure with the rm_vision-migrated values
// (launch_params.yaml serials + node_params.yaml /camera_node and
// /rear_camera_node blocks), and invalid configs are rejected by the same
// fail-fast parser used inside declare().
//
// Values under test (source of truth rm_vision_ws/src/rm_vision_bringup/config):
//   front  DA9066115  exposure 3000us gain 14.7 roi (0,112,1440x800) fps<=0 (max)
//   rear   DA9047663  exposure 3000us gain 14.7 roi (0,0,1440x1024)  fps 50.0
//     (rear ROI/fps come from node_params.yaml:/rear_camera_node — the plan's
//      "roi 0,112,1440,800" list is the canonical FRONT parameter set)

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>
#include <unistd.h>

#include "hik_camera.hpp"

namespace
{

// Test binaries are deployed to output/ next to the plugins; the config root
// is <repo>/config — same executable-relative rule as main.cpp:179-181 and
// src/app_plugin/README.md §1.1.
std::string repoPath(const std::string &relative)
{
    const auto exe_dir = std::filesystem::canonical("/proc/self/exe").parent_path();
    return (exe_dir.parent_path() / relative).string();
}

std::string writeTempJson(const std::string &content)
{
    const auto path = std::filesystem::temp_directory_path() /
                      ("t4_camera_config_test_" + std::to_string(::getpid()) + ".json");
    std::ofstream out(path);
    out << content;
    return path.string();
}

} // namespace

TEST(CameraConfigTest, FrontCameraJsonInjectsParameters)
{
    const std::string path = repoPath("config/plugins/CameraManager.json");
    ASSERT_TRUE(std::filesystem::exists(path)) << "missing config: " << path;

    const app_plugin::CameraParameters params = app_plugin::parseCameraParameters(path);

    // rm_vision launch_params.yaml: front_camera_serial
    EXPECT_EQ(params.serial_number, "DA9066115");
    // node_params.yaml:/camera_node
    EXPECT_DOUBLE_EQ(params.exposure_time, 3000.0);
    EXPECT_DOUBLE_EQ(params.gain, 14.7);
    EXPECT_EQ(params.roi_offset_x, 0);
    EXPECT_EQ(params.roi_offset_y, 112);
    EXPECT_EQ(params.roi_width, 1440);
    EXPECT_EQ(params.roi_height, 800);
    EXPECT_DOUBLE_EQ(params.frame_rate, 0.0); // <= 0 → max FPS
    EXPECT_EQ(params.camera_info_path, "config/plugins/camera_info.yaml");
    ASSERT_TRUE(std::filesystem::exists(repoPath(params.camera_info_path)));

    // Injection into the HikCamera parameter structure (constructor is
    // SDK-free, safe on machines without a camera).
    const app_plugin::HikCamera camera(params);
    EXPECT_EQ(camera.parameters().serial_number, "DA9066115");
    EXPECT_DOUBLE_EQ(camera.parameters().exposure_time, 3000.0);
    EXPECT_DOUBLE_EQ(camera.parameters().gain, 14.7);
    EXPECT_EQ(camera.parameters().roi_offset_y, 112);
    EXPECT_EQ(camera.parameters().roi_width, 1440);
    EXPECT_EQ(camera.parameters().roi_height, 800);
}

TEST(CameraConfigTest, RearCameraJsonInjectsParameters)
{
    const std::string path = repoPath("config/plugins/RearCameraManager.json");
    ASSERT_TRUE(std::filesystem::exists(path)) << "missing config: " << path;

    const app_plugin::CameraParameters params = app_plugin::parseCameraParameters(path);

    // rm_vision launch_params.yaml: rear_camera_serial
    EXPECT_EQ(params.serial_number, "DA9047663");
    // node_params.yaml:/rear_camera_node (inherits exposure/gain from /camera_node)
    EXPECT_DOUBLE_EQ(params.exposure_time, 3000.0);
    EXPECT_DOUBLE_EQ(params.gain, 14.7);
    EXPECT_EQ(params.roi_offset_x, 0);
    EXPECT_EQ(params.roi_offset_y, 0);
    EXPECT_EQ(params.roi_width, 1440);
    EXPECT_EQ(params.roi_height, 1024);
    EXPECT_DOUBLE_EQ(params.frame_rate, 50.0);
    EXPECT_EQ(params.camera_info_path, "config/plugins/camera_info_rear.yaml");
    ASSERT_TRUE(std::filesystem::exists(repoPath(params.camera_info_path)));

    const app_plugin::HikCamera camera(params, "RearCameraManager");
    EXPECT_EQ(camera.parameters().serial_number, "DA9047663");
    EXPECT_EQ(camera.parameters().roi_height, 1024);
    EXPECT_DOUBLE_EQ(camera.parameters().frame_rate, 50.0);
}

TEST(CameraConfigTest, MissingFileIsRejected)
{
    EXPECT_THROW(app_plugin::parseCameraParameters(repoPath("config/plugins/no_such_camera.json")),
                 std::runtime_error);
}

TEST(CameraConfigTest, InvalidFieldsAreRejected)
{
    const std::string base = R"json({
        "serial_number": "DA9047663",
        "exposure_time": 3000.0,
        "gain": 14.7,
        "roi_offset_x": 0,
        "roi_offset_y": 112,
        "roi_width": 1440,
        "roi_height": 800,
        "frame_rate": 0.0,
        "camera_info_path": "config/plugins/camera_info.yaml"
    })json";

    // Empty serial.
    {
        std::string bad = base;
        bad.replace(bad.find("DA9047663"), 9, "");
        EXPECT_THROW(app_plugin::parseCameraParameters(writeTempJson(bad)), std::runtime_error);
    }
    // Non-positive exposure.
    {
        std::string bad = base;
        bad.replace(bad.find("3000.0"), 6, "-5.0");
        EXPECT_THROW(app_plugin::parseCameraParameters(writeTempJson(bad)), std::runtime_error);
    }
    // ROI below SDK minimum.
    {
        std::string bad = base;
        bad.replace(bad.find("1440"), 4, "8");
        EXPECT_THROW(app_plugin::parseCameraParameters(writeTempJson(bad)), std::runtime_error);
    }
    // Missing gain.
    {
        std::string bad = base;
        bad.replace(bad.find("\"gain\": 14.7,"), 14, "");
        EXPECT_THROW(app_plugin::parseCameraParameters(writeTempJson(bad)), std::runtime_error);
    }
    // Negative frame rate.
    {
        std::string bad = base;
        bad.replace(bad.find("0.0"), 3, "-1.0");
        EXPECT_THROW(app_plugin::parseCameraParameters(writeTempJson(bad)), std::runtime_error);
    }
}
