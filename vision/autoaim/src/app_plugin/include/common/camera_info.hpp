#pragma once

// camera_info.yaml 解析单一权威（camera-info parsing single source of truth）。
//
// 三处插件本地的 camera_info 解析实现统一收敛到本头：
//   - detector    nndet::loadCameraInfoYaml        (nn_detector.cpp)
//   - tracker     tracker_manager::loadCameraInfoYaml (armor_solver.cpp)
//   - fire_control load_rear_intrinsics            (planner_config.hpp)
// 替代原先散落的三份手抄实现（含 tracker 一份 ~65 行手写 ROS-style YAML 子集
// 解析器）。采用补头方案：读文件入内存，非 "%YAML" 前缀则前置
// "%YAML:1.0\n---\n" 后经 FileStorage::READ|MEMORY 打开——OpenCV 4.6 的
// FileStorage 对无指令头的标准 YAML 直接抛 "Input file is invalid"，补头后
// 两种方言（标准 YAML 与 OpenCV 方言）都能直读，无需降级阶梯（探测证据见
// task-7；原 tracker 版"主路径静默降级到 fallback"的阶梯因此废弃）。
//
// 错误契约：camera_matrix.data 必须恰 9 元素（缺失/非序列/数量不符 throw
// "camera_info: camera_matrix.data must be a 9-element sequence"）；
// distortion_coefficients.data 尽力读取（节点缺失/空返回空 Mat，是否接受由
// 调用方 wrapper 决定——nndet/tracker 要求非空，planner 完全忽略畸变）。
// 本头与 plugin_topics.hpp 同目录（src/app_plugin/include/），经各插件 target
// 的 `../include` 或 `${CMAKE_SOURCE_DIR}/src/app_plugin/include` include 目录
// 可见（与 plugin_topics.hpp 相同可见性先例），零 CMake 改动。

#include <opencv2/core.hpp>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace common
{

struct CameraInfoYaml
{
    cv::Mat camera_matrix;  // 3x3 CV_64F
    cv::Mat dist_coeffs;    // 1xN CV_64F（缺失/空时为空 Mat）
};

[[nodiscard]] inline CameraInfoYaml loadCameraInfoYaml(const std::filesystem::path & yaml_path)
{
    // OpenCV 4.6 FileStorage rejects standard YAML without the OpenCV-dialect
    // "%YAML:1.0" directive header — read into memory, patch the header, open
    // via MEMORY (approach proven by the former nndet/planner parsers in production).
    std::ifstream file(yaml_path);
    if (!file)
        throw std::runtime_error("failed to open camera_info: " + yaml_path.string());
    std::ostringstream buffer;
    buffer << file.rdbuf();
    std::string content = buffer.str();
    if (content.rfind("%YAML", 0) != 0)
        content = "%YAML:1.0\n---\n" + content;

    cv::FileStorage fs;
    try
    {
        fs.open(content, cv::FileStorage::READ | cv::FileStorage::MEMORY);
    }
    catch (const cv::Exception & e)
    {
        throw std::runtime_error("malformed camera_info '" + yaml_path.string() +
                                 "': " + e.what());
    }
    if (!fs.isOpened())
        throw std::runtime_error("malformed camera_info '" + yaml_path.string() + "'");

    // 相机矩阵：必须恰 9 元素（行主序 3x3）。
    const cv::FileNode k_data = fs["camera_matrix"]["data"];
    if (k_data.empty() || !k_data.isSeq() || k_data.size() != 9)
        throw std::runtime_error("camera_info: camera_matrix.data must be a 9-element sequence");

    std::vector<double> k(9);
    for (int i = 0; i < 9; ++i)
        k_data[i] >> k[i];

    CameraInfoYaml info;
    info.camera_matrix = cv::Mat(k, true).reshape(0, 3).clone();

    // 畸变系数：尽力读取（缺失/空返回空 Mat，是否接受由调用方决定）。
    const cv::FileNode d_data = fs["distortion_coefficients"]["data"];
    if (!d_data.empty() && d_data.isSeq() && d_data.size() >= 1)
    {
        std::vector<double> d;
        d.reserve(d_data.size());
        for (size_t i = 0; i < d_data.size(); ++i)
        {
            double v = 0.0;
            d_data[static_cast<int>(i)] >> v;
            d.push_back(v);
        }
        info.dist_coeffs = cv::Mat(d, true).reshape(0, 1).clone();
    }

    return info;
}

}  // namespace common
