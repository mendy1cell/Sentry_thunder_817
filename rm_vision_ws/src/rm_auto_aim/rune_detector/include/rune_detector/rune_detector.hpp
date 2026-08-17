// Rune detector - OpenVINO YOLOX inference
// Adapted from FYT2024_vision rune_detector

#ifndef RUNE_DETECTOR_RUNE_DETECTOR_HPP_
#define RUNE_DETECTOR_RUNE_DETECTOR_HPP_

#include <filesystem>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <tuple>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <openvino/openvino.hpp>

#include "rune_detector/types.hpp"

namespace rm_rune {
struct GridAndStride {
  int grid0;
  int grid1;
  int stride;
};

class RuneDetector {
public:
  using CallbackType =
      std::function<void(std::vector<RuneObject> &, int64_t, const cv::Mat &)>;

public:
  explicit RuneDetector(const std::filesystem::path &model_path,
                        const std::string &device_name,
                        float conf_threshold = 0.25, int top_k = 128,
                        float nms_threshold = 0.3, bool auto_init = false);

  void init();

  std::future<bool> pushInput(const cv::Mat &rgb_img,
                              int64_t timestamp_nanosec);

  void setCallback(CallbackType callback);

  std::tuple<cv::Point2f, cv::Mat>
  detectRTag(const cv::Mat &img, int binary_thresh, const cv::Point2f &prior);

private:
  bool processCallback(const cv::Mat resized_img,
                       Eigen::Matrix3f transform_matrix,
                       int64_t timestamp_nanosec, const cv::Mat &src_img);

private:
  std::string model_path_;
  std::string device_name_;
  float conf_threshold_;
  int top_k_;
  float nms_threshold_;
  std::mutex mtx_;
  std::vector<int> strides_;
  std::vector<GridAndStride> grid_strides_;

  CallbackType infer_callback_;

  std::unique_ptr<ov::Core> ov_core_;
  std::unique_ptr<ov::CompiledModel> compiled_model_;
};
} // namespace rm_rune
#endif // RUNE_DETECTOR_RUNE_DETECTOR_HPP_
