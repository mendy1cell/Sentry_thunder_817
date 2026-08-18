#ifndef ARMOR_DETECTOR_OPENVINO__DETECTOR_OPENVINO_HPP_
#define ARMOR_DETECTOR_OPENVINO__DETECTOR_OPENVINO_HPP_

#include <atomic>
#include <condition_variable>
#include <eigen3/Eigen/Dense>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include <armor_detector_openvino/types.hpp>
#include <armor_detector_openvino/mono_measure_tool.hpp>
#include <opencv2/opencv.hpp>
#include <openvino/openvino.hpp>


namespace rm_auto_aim
{
struct GridAndStride
{
  int grid0;
  int grid1;
  int stride;
};

class DetectorOpenVino
{
public:
    using DetectorCallback = 
    std::function<void(const std::vector<ArmorObject> &, int64, const cv::Mat &, int64_t)>;

    /**
   * @brief Construct a new OpenVINO Detector object
   *
   * @param model_path IR/ONNX file path
   * @param device_name Target device (CPU, GPU, AUTO)
   * @param conf_threshold Confidence threshold for output filtering
   * @param top_k Topk parameter
   * @param nms_threshold NMS threshold
   * @param auto_init If initializing detector inplace
   */
public:
   explicit DetectorOpenVino(
    const std::filesystem::path & model_path, const std::string & device_name, float conf_threshold = 0.25,
    int top_k = 128, float nms_threshold = 0.3, bool auto_init = false);

    ~DetectorOpenVino();

    //Initialize detector
    void init();

    /**
   * @brief Push a single image to inference (non-blocking, latest-frame strategy)
   *
   * @param rgb_img
   * @param timestamp_nanosec
   * @param receive_time_nanosec
   */
  void pushInput(const cv::Mat & rgb_img, int64_t timestamp_nanosec, int64_t receive_time_nanosec = 0);
  //set the inference callback
  void setCallback(DetectorCallback callback);
  // 停止推理线程（必须在销毁publisher前调用）
  void stop();

  private:
    void inferenceLoop();  // 推理线程主循环
    void processFrame(const cv::Mat & rgb_img, int64_t timestamp_nanosec, int64_t receive_time_nanosec);
private:
    std::string model_path_;
    std::string device_name_;
    float conf_threshold_;
    int top_k_;
    float nms_threshold_;

    //复用内存
    cv::Mat resize_buffer_;
    cv::Mat resized_img_;

    std::vector<int> strides_;
    std::vector<GridAndStride> grid_strides_;
    
     DetectorCallback infer_callback_;
      std::unique_ptr<ov::Core> ov_core_;
      std::unique_ptr<ov::CompiledModel> complied_model_;
      ov::InferRequest infer_request_;
      cv::Mat blob_;

     // 单线程推理 + 最新帧策略
     struct InputFrame {
         cv::Mat img;
         int64_t timestamp_nanosec;
         int64_t receive_time_nanosec;
     };
     std::mutex input_mutex_;
     std::condition_variable input_cv_;
     InputFrame latest_input_;
     bool has_new_input_{false};
     std::atomic<bool> stop_flag_{false};
     std::thread infer_thread_;

     // 双缓冲：相机线程的预分配写入缓冲区（copyTo复用内存，swap零拷贝交接）
     cv::Mat push_buffer_;

};
}

#endif
