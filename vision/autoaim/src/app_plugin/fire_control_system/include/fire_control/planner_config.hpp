#pragma once

// PlannerControl 插件参数文件（config/plugins/PlannerControl.json）解析与校验 +
// 后端相机内参（camera_info_rear.yaml）读取。
//
// 错误契约（G8 #1）：解析+校验在 declare() 内完成（主线程、线程启动前），
// 失败抛异常干净中止启动。纯函数实现，供插件与单测共用。
//
// 参数移植源: rm_serial_driver.cpp:128-141（后端盲跟参数全量枚举，G12）
//   timestamp_offset→target_timeout_sec_ 0.25 / rear_camera_yaw_offset π /
//   rear_lock_rel_yaw_th 15° / rear_handoff_done_th 5° /
//   rear_handoff_timeout_sec 2.0 / rear_lock_confirm_frames 3 /
//   rear_target_default_radius 0.26

#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <string>

#include <glog/logging.h>

#include <opencv2/core.hpp>
#include <opencv2/core/persistence.hpp>

#include "common/camera_info.hpp"
#include "common/paths.hpp"
#include "fire_control/rune_ballistics.hpp"
#include "fire_control/target_selector.hpp"

namespace fire_control
{

struct PlannerControlConfig
{
    SelectorParams params;                 // 盲跟/新鲜度参数（rm_serial_driver.cpp:128-141）
    std::string rear_camera_info_path = "config/plugins/camera_info_rear.yaml";
    RuneBallisticsConfig rune;             // rune 弹道参数（T11c）
    // rune 链开关（T4）："legacy" | "power_rune"，缺省/未知值 → legacy（同 T3 tracker 语义）。
    std::string rune_engine = "legacy";
};

// 解析 + 校验。失败抛 std::runtime_error（带 [PlannerControl] 前缀与字段名）。
// cv::FileStorage 对坏 JSON 直接抛 cv::Exception，统一归一为 std::runtime_error。
inline PlannerControlConfig load_config(const std::filesystem::path &path)
{
    cv::FileStorage storage;
    try
    {
        storage.open(path.string(), cv::FileStorage::READ);
    }
    catch (const cv::Exception &e)
    {
        throw std::runtime_error("[PlannerControl] malformed config '" + path.string() +
                                 "': " + e.what());
    }
    if (!storage.isOpened())
        throw std::runtime_error("[PlannerControl] failed to open config: " + path.string());

    PlannerControlConfig config{};

    auto read_double = [&](const char *field, double &value) {
        const cv::FileNode node = storage[field];
        if (node.empty())
            return false;
        node >> value;
        return true;
    };

    read_double("front_fresh_timeout", config.params.front_fresh_timeout);
    read_double("rear_camera_yaw_offset", config.params.rear_camera_yaw_offset);
    read_double("rear_lock_rel_yaw_th", config.params.rear_lock_rel_yaw_th);
    read_double("rear_handoff_done_th", config.params.rear_handoff_done_th);
    read_double("rear_handoff_timeout_sec", config.params.rear_handoff_timeout_sec);
    read_double("rear_target_default_radius", config.params.rear_target_default_radius);
    const cv::FileNode confirm_node = storage["rear_lock_confirm_frames"];
    if (!confirm_node.empty())
        confirm_node >> config.params.rear_lock_confirm_frames;
    const cv::FileNode camera_node = storage["rear_camera_info_path"];
    if (!camera_node.empty() && camera_node.isString())
        camera_node >> config.rear_camera_info_path;

    // rune 弹道块（T11c，可选；缺省 = node_params.yaml /rune_solver 28.0/9.8）。
    const cv::FileNode rune_node = storage["rune"];
    if (!rune_node.empty() && rune_node.isMap())
    {
        const cv::FileNode bs = rune_node["bullet_speed"];
        if (!bs.empty())
            bs >> config.rune.bullet_speed;
        const cv::FileNode g = rune_node["gravity"];
        if (!g.empty())
            g >> config.rune.gravity;
    }

    // rune_engine 开关（T4）：缺省/未知值 → legacy 并告警（同 T3 tracker 语义——
    // 两配置文件必须同值，declare() 内另有跨配置一致断言兜底）。
    const cv::FileNode engine_node = storage["rune_engine"];
    if (!engine_node.empty() && engine_node.isString())
    {
        engine_node >> config.rune_engine;
        if (config.rune_engine != "legacy" && config.rune_engine != "power_rune")
        {
            LOG(WARNING) << "[PlannerControl] unknown rune_engine '" << config.rune_engine
                         << "' — falling back to 'legacy'";
            config.rune_engine = "legacy";
        }
    }

    // 校验（G8 #1 fail-fast）
    const auto require = [&](bool ok, const std::string &what) {
        if (!ok)
            throw std::runtime_error("[PlannerControl] config '" + path.string() + "': " + what);
    };
    require(std::isfinite(config.params.front_fresh_timeout) &&
                config.params.front_fresh_timeout > 0.0 &&
                config.params.front_fresh_timeout < 10.0,
            "'front_fresh_timeout' must be in (0, 10) seconds");
    require(std::isfinite(config.params.rear_camera_yaw_offset) &&
                std::fabs(config.params.rear_camera_yaw_offset) < 2.0 * M_PI,
            "'rear_camera_yaw_offset' must be a finite angle within ±2π");
    require(std::isfinite(config.params.rear_lock_rel_yaw_th) &&
                config.params.rear_lock_rel_yaw_th > 0.0 &&
                config.params.rear_lock_rel_yaw_th < M_PI,
            "'rear_lock_rel_yaw_th' must be in (0, π) rad");
    require(std::isfinite(config.params.rear_handoff_done_th) &&
                config.params.rear_handoff_done_th > 0.0 &&
                config.params.rear_handoff_done_th < M_PI,
            "'rear_handoff_done_th' must be in (0, π) rad");
    require(std::isfinite(config.params.rear_handoff_timeout_sec) &&
                config.params.rear_handoff_timeout_sec > 0.0 &&
                config.params.rear_handoff_timeout_sec < 60.0,
            "'rear_handoff_timeout_sec' must be in (0, 60) seconds");
    require(config.params.rear_lock_confirm_frames >= 1 &&
                config.params.rear_lock_confirm_frames <= 1000,
            "'rear_lock_confirm_frames' must be in [1, 1000]");
    require(std::isfinite(config.params.rear_target_default_radius) &&
                config.params.rear_target_default_radius > 0.0 &&
                config.params.rear_target_default_radius < 10.0,
            "'rear_target_default_radius' must be in (0, 10) meters");
    require(!config.rear_camera_info_path.empty(),
            "'rear_camera_info_path' must be a non-empty path");
    require(std::isfinite(config.rune.bullet_speed) && config.rune.bullet_speed > 0.0 &&
                config.rune.bullet_speed < 1000.0,
            "'rune.bullet_speed' must be in (0, 1000) m/s");
    require(std::isfinite(config.rune.gravity) && config.rune.gravity > 0.0 &&
                config.rune.gravity < 100.0,
            "'rune.gravity' must be in (0, 100) m/s^2");

    return config;
}

// 后端相机内参（用于后端装甲观测的反投影适配；与
// common/camera_info.hpp 的 loadCameraInfoYaml 同一文件格式）。
struct RearCameraIntrinsics
{
    double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
};

inline RearCameraIntrinsics load_rear_intrinsics(const std::filesystem::path &path)
{
    // 统一走 common/camera_info.hpp 补头解析（标准 YAML 与 OpenCV 方言两兼容）。
    // 矩阵形状等底层错误现由 common 统一报错（异常带上下一层上下文），本函数
    // 只做自身带 [PlannerControl] 前缀的 positivity 校验。
    const common::CameraInfoYaml parsed = common::loadCameraInfoYaml(path);

    const cv::Mat & K = parsed.camera_matrix;  // 3x3 CV_64F（行主序）
    RearCameraIntrinsics intrinsics;
    intrinsics.fx = K.at<double>(0, 0);
    intrinsics.fy = K.at<double>(1, 1);
    intrinsics.cx = K.at<double>(0, 2);
    intrinsics.cy = K.at<double>(1, 2);
    if (!(intrinsics.fx > 0.0) || !(intrinsics.fy > 0.0))
        throw std::runtime_error("[PlannerControl] rear camera info '" + path.string() +
                                 "': focal lengths must be positive");
    return intrinsics;
}

// 配置文件定位：统一走 common/paths.hpp（可执行文件相对；output/app → <repo>/config/）。
inline std::filesystem::path default_config_path()
{
    return common::pluginConfigPath("PlannerControl.json");
}

// 仓库根（可执行文件相对路径解析基准，见 common::executableRoot）。
inline std::filesystem::path executable_root()
{
    return common::executableRoot();
}

} // namespace fire_control
