#pragma once

// ============================================================================
// HikCamera — ROS-free port of
// /home/ben/VSG/reference/rm_vision_ws/src/ros2_hik_camera/src/hik_camera_node.cpp
// (migration task T4, .omo/plans/rm-vision-to-autoaim-frame.md).
//
// Kept from the original capture pipeline (byte-for-byte semantics):
//   * device enumeration by serial number (MV_CC_EnumDevices over USB devices,
//     getDeviceSerial / bufferToString helpers),
//   * MV_CC_SetEnumValue/SetFloatValue exposure & gain (ExposureAuto OFF),
//   * ROI via MV_CC_SetWidth/Height/SetAOIoffsetX/Y (with the original
//     "ROI beyond sensor -> full frame" fallback),
//   * PixelFormat BayerRG8 (fallback BayerGR8) -> PixelType_Gvsp_RGB8_Packed
//     conversion via MV_CC_ConvertPixelType,
//   * frame-rate control ("AcquisitionFrameRateEnable" + "AcquisitionFrameRate",
//     <= 0 meaning max FPS),
//   * SDK-frame-driven capture with a 1000 ms GetImageBuffer timeout.
//
// Deliberate deviations (plugin error contract G8 / capture contract G11):
//   * Startup: the ROS node BLOCKED in its constructor until the requested
//     serial appeared (hik_camera_node.cpp:63-98). tryOpen() instead performs
//     ONE enumeration attempt per call; the owning plugin paces retries at
//     1 Hz and keeps the process alive.
//   * Capture failure: the ROS node shut the whole process down after >5
//     consecutive GetImageBuffer failures (hik_camera_node.cpp:200-203).
//     Here getFrame() restarts grabbing on each failure and, after >5
//     consecutive failures, fully closes the device so the plugin can reopen
//     it — degradation instead of exit.
//   * Exposure/gain hot tuning: ROS on-set-parameter callback -> 1 Hz JSON
//     mtime reload owned by the plugin (ReJson semantics,
//     src/core/utility/config_loader/).
// ============================================================================

#include <string>

#include <opencv2/core.hpp>

#include "MvCameraControl.h"
#include "time/time.hpp"

namespace app_plugin
{

// Camera parameters loaded from config/plugins/<REGISTER name>.json and
// injected into HikCamera. Field values mirror
// rm_vision_ws/src/rm_vision_bringup/config/node_params.yaml (/camera_node,
// /rear_camera_node) and launch_params.yaml (front/rear serials).
struct CameraParameters
{
    std::string serial_number;     // USB3 serial: front DA9066115 / rear DA9047663
    double exposure_time = 5000.0; // microseconds
    double gain = 14.7;
    int roi_offset_x = 0;
    int roi_offset_y = 0;
    int roi_width = 1440;
    int roi_height = 800;
    double frame_rate = 0.0;       // FPS; <= 0 means max FPS (sensor default)
    std::string camera_info_path;  // repo-root relative, e.g. config/plugins/camera_info.yaml
};

// Parse + validate a camera plugin JSON (cv::FileStorage, same reader as
// ReJson / main.cpp runtime config). Throws std::runtime_error when the file
// is missing, unreadable, or any field is missing/invalid — the declare()
// fail-fast contract (src/app_plugin/README.md §1.1) relies on this.
CameraParameters parseCameraParameters(const std::string &json_path);

class HikCamera
{
public:
    explicit HikCamera(const CameraParameters &params, std::string log_tag = "HikCamera");
    ~HikCamera();

    HikCamera(const HikCamera &) = delete;
    HikCamera &operator=(const HikCamera &) = delete;

    [[nodiscard]] bool isOpen() const { return handle_ != nullptr; }
    [[nodiscard]] const CameraParameters &parameters() const { return params_; }

    // One non-blocking open attempt: enumerate USB devices, match by serial,
    // create handle, open, configure (ROI / exposure / gain / frame rate /
    // pixel format), start grabbing. Logs the specific reason and returns
    // false on failure. Never throws (G8: no exception may escape process()).
    bool tryOpen();

    // Blocking capture of one frame — the single blocking wait of the camera
    // plugin (G11: acquisition is SDK-frame-driven, never gated on the ECS
    // channel). On success converts BayerRG8 -> RGB8 into `image` and stamps
    // the receipt time. On failure restarts grabbing; after >5 consecutive
    // failures closes the device (plugin will reopen at its 1 Hz pace).
    bool getFrame(cv::Mat &image, timetool::Timestamp &stamp);

    // Hot-tuning entry points (1 Hz mtime reload path). Return false on SDK
    // rejection; the caller keeps the previous value then.
    bool setExposure(double exposure_time_us);
    bool setGain(double gain);

private:
    // Returns false with the device closed on any hard failure.
    bool configure();

    // SDK teardown (idempotent): StopGrabbing + CloseDevice + DestroyHandle.
    void close();

    CameraParameters params_;
    std::string log_tag_;

    void *handle_ = nullptr;
    MV_IMAGE_BASIC_INFO image_info_{};
    MV_CC_PIXEL_CONVERT_PARAM convert_param_{};
    int fail_count_ = 0;
};

} // namespace app_plugin
