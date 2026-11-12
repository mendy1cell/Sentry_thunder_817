#pragma once
// 跨配置启动断言（本仓库首个该模式）：相机 AOI 裁切偏移与检测器坐标还原
// 偏移必须一致，否则 PnP 全图坐标系统性偏移且无任何报错（漂移无声）。
// 此前该契约靠 5 处手抄值人肉同步；本守卫把它变成 declare 期 fail-fast。
//
// 模式意图（供后续复用）：当"同一物理事实"散落在两个独立配置文件里时，仅在
// declare() 阶段交叉比对两份值、不一致即拒绝启动。这是仓库里第一处跨 JSON
// 断言——此前只有单文件内的键存在性/取值校验（camera_config_test.cpp 钉文件
// 值，本守卫钉跨文件一致性，二者互补）。
#include <opencv2/core.hpp>
#include <stdexcept>
#include <string>
#include <string_view>

#include "common/json.hpp"
#include "common/paths.hpp"

namespace common
{

// 相机 AOI 裁切块的四个偏移/尺寸键（顶层，CameraManager.json 族）。
struct RoiSpec
{
    int offset_x = 0;
    int offset_y = 0;
    int width = 0;
    int height = 0;
};

// 从相机管理器配置读 ROI 块（4 键全必填；缺失/非法 throw）。who 直接传相机
// 配置文件名（顶层键，如 "CameraManager.json"）。
[[nodiscard]] inline RoiSpec loadCameraRoi(std::string_view camera_config_file)
{
    const auto path = common::pluginConfigPath(camera_config_file);
    cv::FileStorage fs;
    try {
        fs.open(path.string(), cv::FileStorage::READ);
    } catch (const cv::Exception &) {
        throw std::runtime_error("roi guard: cannot open " + path.string());
    }
    if (!fs.isOpened())
        throw std::runtime_error("roi guard: cannot open " + path.string());

    const std::string who(camera_config_file);
    return RoiSpec{
        common::readRequired<int>(fs, "roi_offset_x", who),
        common::readRequired<int>(fs, "roi_offset_y", who),
        common::readRequired<int>(fs, "roi_width", who),
        common::readRequired<int>(fs, "roi_height", who),
    };
}

// 检测器 ROI 还原偏移 vs 相机 AOI 偏移的启动一致性断言。
//
// 只锁 offset（不锁 width/height）：相机侧独有宽高，检测器侧没有对应值可
// 比对（检测器只做"把裁切帧坐标平移回全图坐标"的还原，宽高由相机硬件 AOI
// 决定）。offset 必须完全相等——任何一位偏移都会让 PnP 全图坐标系统性偏差，
// 而宽高不匹配不会进入这条还原链。
inline void assertRoiConsistent(int detector_offset_x, int detector_offset_y,
                                std::string_view detector_name, std::string_view camera_config_file)
{
    const RoiSpec roi = loadCameraRoi(camera_config_file);
    if (detector_offset_x != roi.offset_x || detector_offset_y != roi.offset_y)
        throw std::runtime_error(std::string(detector_name) + ": roi offset (" +
                                 std::to_string(detector_offset_x) + "," +
                                 std::to_string(detector_offset_y) + ") != camera AOI (" +
                                 std::to_string(roi.offset_x) + "," + std::to_string(roi.offset_y) +
                                 ") in " + std::string(camera_config_file) +
                                 " — PnP would be biased. " +
                                 "Sync the detector config (or ThunderDetector defaults) with "
                                 "the camera roi block.");
}

}  // namespace common
