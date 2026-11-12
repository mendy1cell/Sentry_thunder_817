#include "hik_camera.hpp"

#include <algorithm>
#include <cstring>
#include <stdexcept>
#include <utility>

#include <glog/logging.h>
#include <opencv2/core/persistence.hpp>

namespace
{

// hik_camera_node.cpp:19-26 — bounded C-string extraction (serial buffers are
// fixed-size char arrays that may not be NUL-terminated).
std::string bufferToString(const unsigned char *buffer, size_t max_len)
{
    size_t len = 0;
    while (len < max_len && buffer[len] != '\0')
        ++len;
    return std::string(reinterpret_cast<const char *>(buffer), len);
}

// hik_camera_node.cpp:28-44 — serial lookup per transport layer.
std::string getDeviceSerial(const MV_CC_DEVICE_INFO *device_info)
{
    if (device_info == nullptr)
        return "";

    switch (device_info->nTLayerType)
    {
    case MV_USB_DEVICE:
        return bufferToString(device_info->SpecialInfo.stUsb3VInfo.chSerialNumber, INFO_MAX_BUFFER_SIZE);
    case MV_GIGE_DEVICE:
        return bufferToString(device_info->SpecialInfo.stGigEInfo.chSerialNumber, 16);
    case MV_CAMERALINK_DEVICE:
        return bufferToString(device_info->SpecialInfo.stCamLInfo.chSerialNumber, INFO_MAX_BUFFER_SIZE);
    default:
        return "";
    }
}

[[noreturn]] void throwConfigError(const std::string &path, const std::string &what)
{
    throw std::runtime_error("[CameraManager] invalid camera config '" + path + "': " + what);
}

} // namespace

namespace app_plugin
{

CameraParameters parseCameraParameters(const std::string &json_path)
{
    cv::FileStorage config;
    try
    {
        config.open(json_path, cv::FileStorage::READ);
    }
    catch (const cv::Exception &e)
    {
        throwConfigError(json_path, std::string("parse failure: ") + e.what());
    }

    if (!config.isOpened())
        throwConfigError(json_path, "file missing or not readable JSON");

    CameraParameters params;

    const cv::FileNode serial_node = config["serial_number"];
    if (serial_node.empty() || !serial_node.isString())
        throwConfigError(json_path, "'serial_number' must be a non-empty string");
    serial_node >> params.serial_number;
    if (params.serial_number.empty())
        throwConfigError(json_path, "'serial_number' must be a non-empty string");

    const cv::FileNode exposure_node = config["exposure_time"];
    if (exposure_node.empty())
        throwConfigError(json_path, "'exposure_time' (us) is missing");
    exposure_node >> params.exposure_time;
    if (params.exposure_time <= 0.0 || params.exposure_time > 1.0e6)
        throwConfigError(json_path, "'exposure_time' must be in (0, 1000000] us");

    const cv::FileNode gain_node = config["gain"];
    if (gain_node.empty())
        throwConfigError(json_path, "'gain' is missing");
    gain_node >> params.gain;
    if (params.gain < 0.0 || params.gain > 100.0)
        throwConfigError(json_path, "'gain' must be in [0, 100]");

    const cv::FileNode roi_x_node = config["roi_offset_x"];
    const cv::FileNode roi_y_node = config["roi_offset_y"];
    const cv::FileNode roi_w_node = config["roi_width"];
    const cv::FileNode roi_h_node = config["roi_height"];
    if (roi_x_node.empty() || roi_y_node.empty() || roi_w_node.empty() || roi_h_node.empty())
        throwConfigError(json_path, "roi fields (roi_offset_x/y, roi_width/height) are incomplete");
    roi_x_node >> params.roi_offset_x;
    roi_y_node >> params.roi_offset_y;
    roi_w_node >> params.roi_width;
    roi_h_node >> params.roi_height;
    if (params.roi_offset_x < 0 || params.roi_offset_y < 0)
        throwConfigError(json_path, "roi offsets must be >= 0");
    if (params.roi_width < 16 || params.roi_height < 16)
        throwConfigError(json_path, "roi width/height must be >= 16 (SDK minimum, hik_camera_node.cpp:265-271)");

    const cv::FileNode fps_node = config["frame_rate"];
    if (fps_node.empty())
        throwConfigError(json_path, "'frame_rate' is missing (<= 0 means max FPS)");
    fps_node >> params.frame_rate;
    if (params.frame_rate < 0.0)
        throwConfigError(json_path, "'frame_rate' must be >= 0");

    const cv::FileNode camera_info_node = config["camera_info_path"];
    if (camera_info_node.empty() || !camera_info_node.isString())
        throwConfigError(json_path, "'camera_info_path' must be a non-empty string");
    camera_info_node >> params.camera_info_path;
    if (params.camera_info_path.empty())
        throwConfigError(json_path, "'camera_info_path' must be a non-empty string");

    return params;
}

HikCamera::HikCamera(const CameraParameters &params, std::string log_tag)
    : params_(params), log_tag_(std::move(log_tag))
{
}

HikCamera::~HikCamera()
{
    close();
    LOG(INFO) << "[" << log_tag_ << "] HikCamera destroyed";
}

bool HikCamera::tryOpen()
{
    if (isOpen())
        return true;

    // hik_camera_node.cpp:61-102 — enumerate USB devices, match by serial.
    // ONE attempt per call (the plugin paces retries at 1 Hz, G8).
    MV_CC_DEVICE_INFO_LIST device_list;
    memset(&device_list, 0, sizeof(device_list));
    const int enum_ret = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
    if (enum_ret != MV_OK)
    {
        LOG(WARNING) << "[" << log_tag_ << "] MV_CC_EnumDevices failed, ret=0x" << std::hex << enum_ret;
        return false;
    }

    LOG(INFO) << "[" << log_tag_ << "] Found camera count = " << device_list.nDeviceNum;

    int selected_device_index = -1;
    for (unsigned int i = 0; i < device_list.nDeviceNum; ++i)
    {
        const std::string serial = getDeviceSerial(device_list.pDeviceInfo[i]);
        LOG(INFO) << "[" << log_tag_ << "] Detected camera index=" << i << " serial=" << serial;
        if (serial == params_.serial_number)
        {
            selected_device_index = static_cast<int>(i);
            break;
        }
    }

    if (selected_device_index < 0)
    {
        // 无设备/序列号不匹配 → 明确日志，进程存活（G8 优雅降级）
        LOG(WARNING) << "[" << log_tag_ << "] device not found by serial '"
                     << params_.serial_number << "', retrying at 1 Hz";
        return false;
    }

    int ret = MV_CC_CreateHandle(&handle_, device_list.pDeviceInfo[selected_device_index]);
    if (ret != MV_OK)
    {
        LOG(WARNING) << "[" << log_tag_ << "] MV_CC_CreateHandle failed, ret=0x" << std::hex << ret;
        handle_ = nullptr;
        return false;
    }

    ret = MV_CC_OpenDevice(handle_);
    if (ret != MV_OK)
    {
        LOG(WARNING) << "[" << log_tag_ << "] MV_CC_OpenDevice failed, ret=0x" << std::hex << ret;
        close();
        return false;
    }

    if (!configure())
    {
        close();
        return false;
    }

    ret = MV_CC_StartGrabbing(handle_);
    if (ret != MV_OK)
    {
        LOG(WARNING) << "[" << log_tag_ << "] MV_CC_StartGrabbing failed, ret=0x" << std::hex << ret;
        close();
        return false;
    }

    fail_count_ = 0;
    LOG(INFO) << "[" << log_tag_ << "] camera serial '" << params_.serial_number
              << "' grabbing (roi " << params_.roi_offset_x << "," << params_.roi_offset_y
              << " " << params_.roi_width << "x" << params_.roi_height
              << ", exposure " << params_.exposure_time << "us, gain " << params_.gain << ")";
    return true;
}

bool HikCamera::configure()
{
    // hik_camera_node.cpp:107-114 + 246-340 (declareParameters port).
    memset(&image_info_, 0, sizeof(image_info_));
    int ret = MV_CC_GetImageInfo(handle_, &image_info_);
    if (ret != MV_OK)
    {
        LOG(WARNING) << "[" << log_tag_ << "] MV_CC_GetImageInfo failed, ret=0x" << std::hex << ret;
        return false;
    }

    // ROI (hik_camera_node.cpp:253-295), including the original fallback:
    // ROI beyond sensor bounds -> full sensor frame.
    int roi_offset_x = params_.roi_offset_x;
    int roi_offset_y = params_.roi_offset_y;
    int roi_width = params_.roi_width;
    int roi_height = params_.roi_height;
    if (roi_width + roi_offset_x > static_cast<int>(image_info_.nWidthMax) ||
        roi_height + roi_offset_y > static_cast<int>(image_info_.nHeightMax))
    {
        LOG(WARNING) << "[" << log_tag_ << "] ROI (" << roi_offset_x << "," << roi_offset_y << " "
                     << roi_width << "x" << roi_height << ") exceeds sensor "
                     << image_info_.nWidthMax << "x" << image_info_.nHeightMax
                     << ", falling back to full frame";
        roi_width = static_cast<int>(image_info_.nWidthMax);
        roi_height = static_cast<int>(image_info_.nHeightMax);
        roi_offset_x = 0;
        roi_offset_y = 0;
    }

    MV_CC_SetWidth(handle_, roi_width);
    MV_CC_SetHeight(handle_, roi_height);
    MV_CC_SetAOIoffsetX(handle_, roi_offset_x);
    MV_CC_SetAOIoffsetY(handle_, roi_offset_y);
    LOG(INFO) << "[" << log_tag_ << "] ROI: " << roi_offset_x << " " << roi_offset_y
              << " " << roi_width << " " << roi_height;

    memset(&convert_param_, 0, sizeof(convert_param_));
    convert_param_.nWidth = roi_width;
    convert_param_.nHeight = roi_height;
    convert_param_.enDstPixelType = PixelType_Gvsp_RGB8_Packed;

    // Exposure (hik_camera_node.cpp:297-308): auto mode OFF + fixed time,
    // clamped into the camera-reported range when available.
    double exposure_time = params_.exposure_time;
    MVCC_FLOATVALUE exposure_range;
    memset(&exposure_range, 0, sizeof(exposure_range));
    if (MV_CC_GetFloatValue(handle_, "ExposureTime", &exposure_range) == MV_OK &&
        (exposure_time < exposure_range.fMin || exposure_time > exposure_range.fMax))
    {
        LOG(WARNING) << "[" << log_tag_ << "] exposure " << exposure_time
                     << "us outside [" << exposure_range.fMin << ", " << exposure_range.fMax
                     << "], clamping";
        exposure_time = std::max(exposure_range.fMin,
                                 std::min(exposure_range.fMax, static_cast<float>(exposure_time)));
    }
    MV_CC_SetEnumValue(handle_, "ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
    MV_CC_SetFloatValue(handle_, "ExposureTime", static_cast<float>(exposure_time));
    LOG(INFO) << "[" << log_tag_ << "] Exposure time: " << exposure_time;

    // Frame rate (hik_camera_node.cpp:222-244, configureFrameRate port).
    const double frame_rate = params_.frame_rate;
    if (MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", frame_rate > 0.0) != MV_OK)
        LOG(WARNING) << "[" << log_tag_ << "] failed to set AcquisitionFrameRateEnable";
    else if (frame_rate <= 0.0)
        LOG(INFO) << "[" << log_tag_ << "] AcquisitionFrameRateEnable disabled (Max FPS)";
    else if (MV_CC_SetFloatValue(handle_, "AcquisitionFrameRate", static_cast<float>(frame_rate)) != MV_OK)
        LOG(WARNING) << "[" << log_tag_ << "] failed to set AcquisitionFrameRate";
    else
        LOG(INFO) << "[" << log_tag_ << "] AcquisitionFrameRate set to " << frame_rate << " FPS";

    // Pixel format (hik_camera_node.cpp:323-330): BayerRG8 preferred
    // (bandwidth optimized), BayerGR8 fallback.
    if (MV_CC_SetEnumValue(handle_, "PixelFormat", PixelType_Gvsp_BayerRG8) != MV_OK)
    {
        LOG(WARNING) << "[" << log_tag_ << "] failed to set PixelFormat BayerRG8, trying BayerGR8";
        MV_CC_SetEnumValue(handle_, "PixelFormat", PixelType_Gvsp_BayerGR8);
    }
    else
    {
        LOG(INFO) << "[" << log_tag_ << "] PixelFormat set to BayerRG8 (Bandwidth Optimized)";
    }

    // Gain (hik_camera_node.cpp:332-339), clamped into the reported range.
    double gain = params_.gain;
    MVCC_FLOATVALUE gain_range;
    memset(&gain_range, 0, sizeof(gain_range));
    if (MV_CC_GetFloatValue(handle_, "Gain", &gain_range) == MV_OK &&
        (gain < gain_range.fMin || gain > gain_range.fMax))
    {
        LOG(WARNING) << "[" << log_tag_ << "] gain " << gain << " outside ["
                     << gain_range.fMin << ", " << gain_range.fMax << "], clamping";
        gain = std::max(gain_range.fMin, std::min(gain_range.fMax, static_cast<float>(gain)));
    }
    MV_CC_SetFloatValue(handle_, "Gain", static_cast<float>(gain));
    LOG(INFO) << "[" << log_tag_ << "] Gain: " << gain;

    return true;
}

bool HikCamera::getFrame(cv::Mat &image, timetool::Timestamp &stamp)
{
    if (!isOpen())
        return false;

    // hik_camera_node.cpp:154-198 capture loop body, one frame per call.
    MV_FRAME_OUT out_frame;
    memset(&out_frame, 0, sizeof(out_frame));
    const int ret = MV_CC_GetImageBuffer(handle_, &out_frame, 1000);
    if (ret != MV_OK)
    {
        LOG(WARNING) << "[" << log_tag_ << "] Get buffer failed! ret: 0x" << std::hex << ret;
        MV_CC_StopGrabbing(handle_);
        MV_CC_StartGrabbing(handle_);
        ++fail_count_;
        if (fail_count_ > 5)
        {
            // hik_camera_node.cpp:200-203 shut the process down here;
            // plugin-level degradation instead (G8): close + 1 Hz reopen.
            LOG(WARNING) << "[" << log_tag_ << "] " << fail_count_
                         << " consecutive capture failures, closing device for reopen";
            close();
        }
        return false;
    }

    stamp = timetool::now(); // 收帧时刻（与 ECSData.timestamp 同一时基）

    image.create(out_frame.stFrameInfo.nHeight, out_frame.stFrameInfo.nWidth, CV_8UC3);
    convert_param_.pDstBuffer = image.data;
    convert_param_.nDstBufferSize = static_cast<unsigned int>(image.total() * image.elemSize());
    convert_param_.pSrcData = out_frame.pBufAddr;
    convert_param_.nSrcDataLen = out_frame.stFrameInfo.nFrameLen;
    convert_param_.enSrcPixelType = out_frame.stFrameInfo.enPixelType;

    const int convert_ret = MV_CC_ConvertPixelType(handle_, &convert_param_);
    MV_CC_FreeImageBuffer(handle_, &out_frame);

    if (convert_ret != MV_OK)
    {
        LOG(WARNING) << "[" << log_tag_ << "] ConvertPixelType failed, ret: 0x"
                     << std::hex << convert_ret;
        return false;
    }

    fail_count_ = 0;
    return true;
}

bool HikCamera::setExposure(double exposure_time_us)
{
    if (!isOpen())
        return false;
    if (MV_CC_SetFloatValue(handle_, "ExposureTime", static_cast<float>(exposure_time_us)) != MV_OK)
    {
        LOG(WARNING) << "[" << log_tag_ << "] hot-set exposure " << exposure_time_us << "us failed";
        return false;
    }
    return true;
}

bool HikCamera::setGain(double gain)
{
    if (!isOpen())
        return false;
    if (MV_CC_SetFloatValue(handle_, "Gain", static_cast<float>(gain)) != MV_OK)
    {
        LOG(WARNING) << "[" << log_tag_ << "] hot-set gain " << gain << " failed";
        return false;
    }
    return true;
}

void HikCamera::close()
{
    if (handle_ == nullptr)
        return;
    MV_CC_StopGrabbing(handle_);
    MV_CC_CloseDevice(handle_);
    MV_CC_DestroyHandle(&handle_);
    handle_ = nullptr;
    fail_count_ = 0;
}

} // namespace app_plugin
