//相机控制
#include "MvCameraControl.h"

//ROS
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/float64.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/utilities.hpp>
#include <rclcpp/logging.hpp>
#include <camera_info_manager/camera_info_manager.hpp>
#include <image_transport/image_transport.hpp>
#include <cstring>
#include <stdexcept>

namespace
{

std::string bufferToString(const unsigned char * buffer, size_t max_len)
{
  size_t len = 0;
  while (len < max_len && buffer[len] != '\0') {
    ++len;
  }
  return std::string(reinterpret_cast<const char *>(buffer), len);
}

std::string getDeviceSerial(const MV_CC_DEVICE_INFO * device_info)
{
  if (device_info == nullptr) {
    return "";
  }

  switch (device_info->nTLayerType) {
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

}  // namespace

namespace hik_camera
{

class HikCameraNode : public rclcpp::Node
{
public:
  HikCameraNode(const rclcpp::NodeOptions & options) : Node("hik_camera_li", options)
  {
    RCLCPP_INFO(this->get_logger(), "Starting HikCameraNode!");
    const int device_index = this->declare_parameter("device_index", 0);
    const auto camera_serial = this->declare_parameter("camera_serial", std::string(""));

    // enum device
    MV_CC_DEVICE_INFO_LIST device_list;
    int selected_device_index = -1;
    while (rclcpp::ok()) {
      nRet_ = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
      RCLCPP_INFO(this->get_logger(), "Found camera count = %d", device_list.nDeviceNum);

      selected_device_index = -1;
      if (camera_serial.empty()) {
        if (device_index >= 0 && device_index < static_cast<int>(device_list.nDeviceNum)) {
          selected_device_index = device_index;
        }
      } else {
        for (unsigned int i = 0; i < device_list.nDeviceNum; ++i) {
          const auto serial = getDeviceSerial(device_list.pDeviceInfo[i]);
          RCLCPP_INFO(this->get_logger(), "Detected camera index=%u serial=%s", i, serial.c_str());
          if (serial == camera_serial) {
            selected_device_index = static_cast<int>(i);
            break;
          }
        }
      }

      if (selected_device_index >= 0) {
        break;
      }

      if (camera_serial.empty()) {
        RCLCPP_ERROR(this->get_logger(),
          "Requested camera index %d unavailable, found count = %d",
          device_index, device_list.nDeviceNum);
      } else {
        RCLCPP_ERROR(this->get_logger(),
          "Requested camera serial %s unavailable, retrying...",
          camera_serial.c_str());
      }
      RCLCPP_INFO(this->get_logger(), "Enum state: [%x]", nRet_);
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    if (selected_device_index < 0) {
      throw std::runtime_error("No camera device selected");
    }

    MV_CC_CreateHandle(&camera_handle_, device_list.pDeviceInfo[selected_device_index]);

    MV_CC_OpenDevice(camera_handle_);
    // Get camera infomation
    MV_CC_GetImageInfo(camera_handle_, &image_info_);
    image_msg_.data.resize(image_info_.nWidthMax * image_info_.nHeightMax * 3);

    // Init convert param
    convert_param_.nWidth = image_info_.nWidthValue;
    convert_param_.nHeight = image_info_.nHeightValue;
    convert_param_.enDstPixelType = PixelType_Gvsp_RGB8_Packed;

    bool use_sensor_data_qos = this->declare_parameter("use_sensor_data_qos", true);
    auto qos = use_sensor_data_qos ? rmw_qos_profile_sensor_data : rmw_qos_profile_default;
    camera_pub_ = image_transport::create_camera_publisher(this, "image_raw", qos);
    fps_pub_ = this->create_publisher<std_msgs::msg::Float64>("camera_fps", 10);

    declareParameters();

    MV_CC_StartGrabbing(camera_handle_);

    // Load camera info
    camera_name_ = this->declare_parameter("camera_name", "narrow_stereo");
    camera_info_manager_ = std::make_unique<camera_info_manager::CameraInfoManager>(this, camera_name_);
    auto camera_info_url = this->declare_parameter("camera_info_url", "package://hik_camera/config/camera_info.yaml");
    if(camera_info_manager_->validateURL(camera_info_url)){
      camera_info_manager_->loadCameraInfo(camera_info_url);
      camera_info_msg_ = camera_info_manager_->getCameraInfo();
      camera_info_msg_.width = static_cast<uint32_t>(roi_width_);
      camera_info_msg_.height = static_cast<uint32_t>(roi_height_);
      camera_info_msg_.roi.x_offset = static_cast<uint32_t>(roi_offset_x_);
      camera_info_msg_.roi.y_offset = static_cast<uint32_t>(roi_offset_y_);
      camera_info_msg_.roi.width = static_cast<uint32_t>(roi_width_);
      camera_info_msg_.roi.height = static_cast<uint32_t>(roi_height_);
      camera_info_msg_.roi.do_rectify = false;
    }else{
      RCLCPP_INFO(this->get_logger(), "Invalid camera info URL: %s", camera_info_url.c_str());
    }

    params_callback_handle_ = add_on_set_parameters_callback(
      std::bind(&HikCameraNode::parametersCallback, this, std::placeholders::_1));
    const auto frame_id =
      this->declare_parameter("frame_id", std::string("camera_optical_frame"));
    capture_thread_ = std::thread{[this, frame_id]() -> void {
      MV_FRAME_OUT out_frame;
      RCLCPP_INFO(this->get_logger(), "Publishing image!");
      image_msg_.header.frame_id = frame_id;
      image_msg_.encoding = "rgb8";
      auto last_fps_time = std::chrono::steady_clock::now();
      int frame_count = 0;
      while(rclcpp::ok())
      {
        int nRet = MV_CC_GetImageBuffer(camera_handle_, &out_frame, 1000);
        if(MV_OK == nRet){
          const auto frame_buffer_size =
            static_cast<size_t>(out_frame.stFrameInfo.nWidth) *
            static_cast<size_t>(out_frame.stFrameInfo.nHeight) * 3;
          image_msg_.data.resize(frame_buffer_size);

          convert_param_.pDstBuffer = image_msg_.data.data();
          convert_param_.nDstBufferSize = image_msg_.data.size();
          convert_param_.pSrcData = out_frame.pBufAddr;
          convert_param_.nSrcDataLen = out_frame.stFrameInfo.nFrameLen;
          convert_param_.enSrcPixelType = out_frame.stFrameInfo.enPixelType;

          MV_CC_ConvertPixelType(camera_handle_, &convert_param_);

          image_msg_.header.stamp = this->now();
          image_msg_.height = out_frame.stFrameInfo.nHeight;
          image_msg_.width = out_frame.stFrameInfo.nWidth;
          image_msg_.step = out_frame.stFrameInfo.nWidth * 3;

          camera_info_msg_.header = image_msg_.header;
          camera_pub_.publish(image_msg_, camera_info_msg_);

          frame_count++;
          const auto now = std::chrono::steady_clock::now();
          const auto elapsed_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(now - last_fps_time).count();
          if (elapsed_ms >= 1000) {
            std_msgs::msg::Float64 fps_msg;
            fps_msg.data = frame_count * 1000.0 / static_cast<double>(elapsed_ms);
            fps_pub_->publish(fps_msg);
            frame_count = 0;
            last_fps_time = now;
          }

          MV_CC_FreeImageBuffer(camera_handle_, &out_frame);
          fail_count_ = 0;
        }else{
          RCLCPP_WARN(this->get_logger(), "Get buffer failed! nRet: [%x]", nRet);
          MV_CC_StopGrabbing(camera_handle_);
          MV_CC_StartGrabbing(camera_handle_);
          fail_count_++;
        }

        if(fail_count_ > 5){
          RCLCPP_FATAL(this->get_logger(), "Camera failed!");
          rclcpp::shutdown();
        }
      }
    }};
  }

  ~HikCameraNode() override
  {
    if (capture_thread_.joinable()) {
      capture_thread_.join();
    }
    if (camera_handle_) {
      MV_CC_StopGrabbing(camera_handle_);
      MV_CC_CloseDevice(camera_handle_);
      MV_CC_DestroyHandle(&camera_handle_);
    }
    RCLCPP_INFO(this->get_logger(), "HikCameraNode destroyed!");
  }

private:
  bool configureFrameRate(double frame_rate)
  {
    int status = MV_CC_SetBoolValue(camera_handle_, "AcquisitionFrameRateEnable", frame_rate > 0.0);
    if (MV_OK != status) {
      RCLCPP_WARN(
        this->get_logger(), "Failed to set AcquisitionFrameRateEnable, ret: %x", status);
      return false;
    }

    if (frame_rate <= 0.0) {
      RCLCPP_INFO(this->get_logger(), "AcquisitionFrameRateEnable disabled (Max FPS)");
      return true;
    }

    status = MV_CC_SetFloatValue(camera_handle_, "AcquisitionFrameRate", frame_rate);
    if (MV_OK != status) {
      RCLCPP_WARN(this->get_logger(), "Failed to set AcquisitionFrameRate, ret: %x", status);
      return false;
    }

    RCLCPP_INFO(this->get_logger(), "AcquisitionFrameRate set to %.2f FPS", frame_rate);
    return true;
  }

  void declareParameters()
  {
    rcl_interfaces::msg::ParameterDescriptor param_desc;
    MVCC_FLOATVALUE f_value;
    param_desc.integer_range.resize(1);
    param_desc.integer_range[0].step = 1;

    //ROI
    param_desc.description = "ROI Offset X";
    param_desc.integer_range[0].from_value = 0;
    param_desc.integer_range[0].to_value = image_info_.nWidthMax - 1;
    int roi_offset_x = this->declare_parameter("roi_offset_x", 0, param_desc);

    param_desc.description = "ROI Offset Y";
    param_desc.integer_range[0].from_value = 0;
    param_desc.integer_range[0].to_value = image_info_.nHeightMax - 1;
    int roi_offset_y = this->declare_parameter("roi_offset_y", 0, param_desc);

    param_desc.description = "ROI Width";
    param_desc.integer_range[0].from_value = 16;
    param_desc.integer_range[0].to_value = image_info_.nWidthMax;
    int roi_width = this->declare_parameter("roi_width", static_cast<int>(image_info_.nWidthMax), param_desc);

    param_desc.description = "ROI Height";
    param_desc.integer_range[0].from_value = 16;
    param_desc.integer_range[0].to_value = image_info_.nHeightMax;
    int roi_height = this->declare_parameter("roi_height", static_cast<int>(image_info_.nHeightMax), param_desc);

    if(roi_width + roi_offset_x > static_cast<int>(image_info_.nWidthMax) || roi_height + roi_offset_y > static_cast<int>(image_info_.nHeightMax))
    {
      roi_width = static_cast<int>(image_info_.nWidthMax);
      roi_height = static_cast<int>(image_info_.nHeightMax);
      roi_offset_x = 0;
      roi_offset_y = 0;
    }

    MV_CC_SetWidth(camera_handle_, roi_width);
    MV_CC_SetHeight(camera_handle_, roi_height);
    MV_CC_SetAOIoffsetX(camera_handle_, roi_offset_x);
    MV_CC_SetAOIoffsetY(camera_handle_, roi_offset_y);

    RCLCPP_INFO(this->get_logger(), "ROI: %d %d %d %d", roi_offset_x, roi_offset_y, roi_width, roi_height);

    roi_offset_x_ = roi_offset_x;
    roi_offset_y_ = roi_offset_y;
    roi_width_ = roi_width;
    roi_height_ = roi_height;

    convert_param_.nWidth = roi_width;
    convert_param_.nHeight = roi_height;

    // Exposure time
    param_desc.description = "Exposure time in microseconds";
    MV_CC_GetFloatValue(camera_handle_, "ExposureTime", &f_value);
    param_desc.integer_range[0].from_value = f_value.fMin;
    param_desc.integer_range[0].to_value = f_value.fMax;
    double exposure_time = this->declare_parameter("exposure_time", 5000, param_desc);

    // AutoEcposure
    MV_CC_SetEnumValue(camera_handle_, "ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);

    MV_CC_SetFloatValue(camera_handle_, "ExposureTime", exposure_time);
    RCLCPP_INFO(this->get_logger(), "Exposure time: %f", exposure_time);

    // Frame Rate Control
    rcl_interfaces::msg::ParameterDescriptor frame_rate_desc;
    frame_rate_desc.description = "Frame rate in FPS, <= 0 means max FPS";
    MVCC_FLOATVALUE frame_rate_value;
    if (MV_OK == MV_CC_GetFloatValue(camera_handle_, "AcquisitionFrameRate", &frame_rate_value)) {
      frame_rate_desc.floating_point_range.resize(1);
      frame_rate_desc.floating_point_range[0].from_value = 0.0;
      frame_rate_desc.floating_point_range[0].to_value = frame_rate_value.fMax;
      frame_rate_desc.floating_point_range[0].step = 1.0;
    }
    double frame_rate = this->declare_parameter("frame_rate", 0.0, frame_rate_desc);
    configureFrameRate(frame_rate);

    // set srcPixel Format
    int nRet = MV_CC_SetEnumValue(camera_handle_, "PixelFormat", PixelType_Gvsp_BayerRG8);
    if (MV_OK != nRet) {
      RCLCPP_WARN(this->get_logger(), "Failed to set PixelFormat to BayerRG8, ret: %x. Trying BayerGR8...", nRet);
      MV_CC_SetEnumValue(camera_handle_, "PixelFormat", PixelType_Gvsp_BayerGR8);
    } else {
      RCLCPP_INFO(this->get_logger(), "PixelFormat set to BayerRG8 (Bandwidth Optimized)");
    }

    // Gain
    param_desc.description = "Gain";
    MV_CC_GetFloatValue(camera_handle_, "Gain", &f_value);
    param_desc.integer_range[0].from_value = f_value.fMin;
    param_desc.integer_range[0].to_value = f_value.fMax;
    double gain = this->declare_parameter("gain", f_value.fCurValue, param_desc);
    MV_CC_SetFloatValue(camera_handle_, "Gain", gain);
    RCLCPP_INFO(this->get_logger(), "Gain: %f", gain);
  }
//param callback

  rcl_interfaces::msg::SetParametersResult parametersCallback(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto & param : parameters) {
      if (param.get_name() == "exposure_time") {
        int status = MV_CC_SetFloatValue(camera_handle_, "ExposureTime", param.as_int());
        if (MV_OK != status) {
          result.successful = false;
          result.reason = "Failed to set exposure time, status = " + std::to_string(status);
          break;
        }
      } else if (param.get_name() == "gain") {
        int status = MV_CC_SetFloatValue(camera_handle_, "Gain", param.as_double());
        if (MV_OK != status) {
          result.successful = false;
          result.reason = "Failed to set gain, status = " + std::to_string(status);
          break;
        }
      } else if (param.get_name() == "frame_rate") {
        if (!configureFrameRate(param.as_double())) {
          result.successful = false;
          result.reason = "Failed to set frame rate";
          break;
        }
      }
    }
    return result;
  }

  // Member variables
  sensor_msgs::msg::Image image_msg_;
  image_transport::CameraPublisher camera_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr fps_pub_;

  int nRet_ = MV_OK;
  void * camera_handle_ = nullptr;
  MV_IMAGE_BASIC_INFO image_info_;

  MV_CC_PIXEL_CONVERT_PARAM convert_param_;

  std::string camera_name_;
  sensor_msgs::msg::CameraInfo camera_info_msg_;
  std::unique_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;
  int roi_offset_x_ = 0;
  int roi_offset_y_ = 0;
  int roi_width_ = 0;
  int roi_height_ = 0;

  int fail_count_ = 0;
  std::thread capture_thread_;

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr params_callback_handle_;
};

}  // namespace hik_camera

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(hik_camera::HikCameraNode)
