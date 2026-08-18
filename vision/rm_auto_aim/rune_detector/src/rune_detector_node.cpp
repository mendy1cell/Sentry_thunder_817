// Rune detector ROS2 node implementation
// Adapted from FYT2024_vision rune_detector_node

#include "rune_detector/rune_detector_node.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <rmw/qos_profiles.h>

#include <rclcpp/qos.hpp>

#include <algorithm>
#include <array>
#include <filesystem>
#include <numeric>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <opencv2/imgproc.hpp>

#include "rune_detector/types.hpp"

namespace rm_rune {

// Resolve package:// URLs to filesystem paths
static std::filesystem::path resolvePackageUrl(const std::string &url) {
  if (url.substr(0, 10) == "package://") {
    auto rest = url.substr(10);
    auto slash_pos = rest.find('/');
    auto pkg = rest.substr(0, slash_pos);
    auto path = rest.substr(slash_pos);
    return std::filesystem::path(
               ament_index_cpp::get_package_share_directory(pkg)) /
           path;
  }
  return std::filesystem::path(url);
}

RuneDetectorNode::RuneDetectorNode(const rclcpp::NodeOptions &options)
    : Node("rune_detector", options), is_rune_(false) {
  RCLCPP_INFO(get_logger(), "Starting RuneDetectorNode!");

  frame_id_ = declare_parameter("frame_id", "camera_optical_frame");
  detect_r_tag_ = declare_parameter("detect_r_tag", true);
  binary_thresh_ = declare_parameter("min_lightness", 100);
  requests_limit_ = declare_parameter("requests_limit", 5);

  // Default detect color (0=RED, 1=BLUE)
  int detect_color_int = declare_parameter("detect_color", 0);
  detect_color_ = static_cast<EnemyColor>(detect_color_int);

  // Detector
  rune_detector_ = initDetector();
  // Rune Publisher
  rune_pub_ = this->create_publisher<auto_aim_interfaces::msg::RuneTarget>(
      "rune_detector/rune_target", rclcpp::SensorDataQoS());

  // Debug Publishers
  this->debug_ = declare_parameter("debug", true);
  if (this->debug_) {
    createDebugPublishers();
  }
  auto qos = rclcpp::SensorDataQoS();
  qos.keep_last(1);
  img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      "image_raw", qos,
      std::bind(&RuneDetectorNode::imageCallback, this, std::placeholders::_1));
  set_rune_mode_srv_ = this->create_service<std_srvs::srv::SetBool>(
      "rune_detector/set_mode",
      std::bind(&RuneDetectorNode::setModeCallback, this, std::placeholders::_1,
                std::placeholders::_2));
}

std::unique_ptr<RuneDetector> RuneDetectorNode::initDetector() {
  std::string model_path = this->declare_parameter(
      "detector.model", "package://rune_detector/model/yolox_rune_3.6m.onnx");
  std::string device_type =
      this->declare_parameter("detector.device_type", "AUTO");

  if (model_path.empty()) {
    RCLCPP_ERROR(get_logger(), "Model path is empty!");
    throw std::runtime_error("Model path is empty");
  }
  RCLCPP_INFO(get_logger(), "model : %s, device : %s", model_path.c_str(),
              device_type.c_str());

  float conf_threshold =
      this->declare_parameter("detector.confidence_threshold", 0.50);
  int top_k = this->declare_parameter("detector.top_k", 128);
  float nms_threshold = this->declare_parameter("detector.nms_threshold", 0.3);

  namespace fs = std::filesystem;
  fs::path resolved_path = resolvePackageUrl(model_path);
  if (!fs::exists(resolved_path)) {
    RCLCPP_ERROR(get_logger(), "Model not found: %s",
                 resolved_path.string().c_str());
    throw std::runtime_error(resolved_path.string() + " Not Found");
  }

  // Set dynamic parameter callback
  on_set_parameters_callback_handle_ =
      this->add_on_set_parameters_callback(std::bind(
          &RuneDetectorNode::onSetParameters, this, std::placeholders::_1));

  // Create detector
  auto rune_detector = std::make_unique<RuneDetector>(
      resolved_path, device_type, conf_threshold, top_k, nms_threshold);
  // Set detect callback
  rune_detector->setCallback(std::bind(
      &RuneDetectorNode::inferResultCallback, this, std::placeholders::_1,
      std::placeholders::_2, std::placeholders::_3));
  // init detector
  rune_detector->init();
  return rune_detector;
}

void RuneDetectorNode::imageCallback(
    const sensor_msgs::msg::Image::ConstSharedPtr msg) {
  if (is_rune_ == false) {
    return;
  }

  while (detect_requests_.size() > static_cast<size_t>(requests_limit_)) {
    detect_requests_.front().get();
    detect_requests_.pop();
  }

  auto timestamp = rclcpp::Time(msg->header.stamp);
  frame_id_ = msg->header.frame_id;
  auto img = cv_bridge::toCvCopy(msg, "rgb8")->image;

  detect_requests_.push(
      rune_detector_->pushInput(img, timestamp.nanoseconds()));
};

rcl_interfaces::msg::SetParametersResult
RuneDetectorNode::onSetParameters(std::vector<rclcpp::Parameter> parameters) {
  rcl_interfaces::msg::SetParametersResult result;
  for (const auto &param : parameters) {
    if (param.get_name() == "binary_thresh") {
      binary_thresh_ = param.as_int();
    } else if (param.get_name() == "detect_color") {
      detect_color_ = static_cast<EnemyColor>(param.as_int());
    }
  }
  result.successful = true;
  return result;
}

void RuneDetectorNode::inferResultCallback(std::vector<RuneObject> &objs,
                                           int64_t timestamp_nanosec,
                                           const cv::Mat &src_img) {
  auto timestamp = rclcpp::Time(timestamp_nanosec);
  cv::Mat debug_img;
  if (debug_) {
    debug_img = src_img.clone();
  }

  auto_aim_interfaces::msg::RuneTarget rune_msg;
  rune_msg.header.frame_id = frame_id_;
  rune_msg.header.stamp = timestamp;
  rune_msg.is_big_rune = is_big_rune_;

  // Erase all objects that don't match the color
  objs.erase(std::remove_if(objs.begin(), objs.end(),
                            [c = detect_color_](const auto &obj) -> bool {
                              return obj.color != c;
                            }),
             objs.end());

  if (!objs.empty()) {
    std::sort(objs.begin(), objs.end(),
              [](const RuneObject &a, const RuneObject &b) {
                return a.prob > b.prob;
              });

    cv::Point2f r_tag;
    cv::Mat binary_roi = cv::Mat::zeros(1, 1, CV_8UC3);
    if (detect_r_tag_) {
      std::tie(r_tag, binary_roi) = rune_detector_->detectRTag(
          src_img, binary_thresh_, objs.at(0).pts.r_center);
    } else {
      r_tag = std::accumulate(
          objs.begin(), objs.end(), cv::Point2f(0, 0),
          [n = static_cast<float>(objs.size())](cv::Point2f p, auto &o) {
            return p + o.pts.r_center / n;
          });
    }
    std::for_each(objs.begin(), objs.end(),
                  [r = r_tag](RuneObject &obj) { obj.pts.r_center = r; });

    if (debug_ && !debug_img.empty()) {
      cv::Rect roi = cv::Rect(debug_img.cols - binary_roi.cols, 0,
                              binary_roi.cols, binary_roi.rows);
      if (roi.width > 0 && roi.height > 0) {
        binary_roi.copyTo(debug_img(roi));
        cv::rectangle(debug_img, roi, cv::Scalar(150, 150, 150), 2);
      }
    }

    auto result_it = std::find_if(
        objs.begin(), objs.end(), [c = detect_color_](const auto &obj) -> bool {
          return obj.type == RuneType::INACTIVATED && obj.color == c;
        });

    if (result_it != objs.end()) {
      rune_msg.is_lost = false;
      rune_msg.pts[0].x = result_it->pts.r_center.x;
      rune_msg.pts[0].y = result_it->pts.r_center.y;
      rune_msg.pts[1].x = result_it->pts.bottom_left.x;
      rune_msg.pts[1].y = result_it->pts.bottom_left.y;
      rune_msg.pts[2].x = result_it->pts.top_left.x;
      rune_msg.pts[2].y = result_it->pts.top_left.y;
      rune_msg.pts[3].x = result_it->pts.top_right.x;
      rune_msg.pts[3].y = result_it->pts.top_right.y;
      rune_msg.pts[4].x = result_it->pts.bottom_right.x;
      rune_msg.pts[4].y = result_it->pts.bottom_right.y;
    } else {
      rune_msg.is_lost = true;
    }
  } else {
    rune_msg.is_lost = true;
  }

  rune_pub_->publish(std::move(rune_msg));

  if (debug_) {
    if (debug_img.empty()) {
      return;
    }

    for (auto &obj : objs) {
      auto pts = obj.pts.toVector2f();
      cv::Point2f aim_point =
          std::accumulate(pts.begin() + 1, pts.end(), cv::Point2f(0, 0)) / 4;

      cv::Scalar line_color = obj.type == RuneType::INACTIVATED
                                  ? cv::Scalar(50, 255, 50)
                                  : cv::Scalar(255, 50, 255);
      char prob_text[32];
      snprintf(prob_text, sizeof(prob_text), "%.2f", obj.prob);
      cv::putText(debug_img, prob_text, cv::Point2i(pts[1]),
                  cv::FONT_HERSHEY_SIMPLEX, 0.8, line_color, 2);
      cv::polylines(debug_img, obj.pts.toVector2i(), true, line_color, 2);
      cv::circle(debug_img, aim_point, 5, line_color, -1);

      std::string rune_type =
          obj.type == RuneType::INACTIVATED ? "_HIT" : "_OK";
      std::string rune_color = enemyColorToString(obj.color);
      cv::putText(debug_img, rune_color + rune_type, cv::Point2i(pts[2]),
                  cv::FONT_HERSHEY_SIMPLEX, 0.8, line_color, 2);
    }

    auto end = this->get_clock()->now();
    auto duration = end.seconds() - timestamp.seconds();
    char latency_text[64];
    snprintf(latency_text, sizeof(latency_text), "Latency: %.3fms",
             duration * 1000);
    cv::putText(debug_img, latency_text, cv::Point2i(10, 30),
                cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 255), 2);
    result_img_pub_.publish(
        cv_bridge::CvImage(rune_msg.header, "rgb8", debug_img).toImageMsg());
  }
}

void RuneDetectorNode::setModeCallback(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
  response->success = true;

  if (request->data) {
    is_rune_ = true;
    response->message = "Rune detector enabled";
    if (img_sub_ == nullptr) {
      img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
          "image_raw", rclcpp::SensorDataQoS(),
          std::bind(&RuneDetectorNode::imageCallback, this,
                    std::placeholders::_1));
    }
  } else {
    is_rune_ = false;
    is_big_rune_ = false;
    response->message = "Rune detector disabled";
  }

  RCLCPP_WARN(get_logger(), "Set Rune Mode: %s",
              is_rune_ ? "ENABLED" : "DISABLED");
}

void RuneDetectorNode::createDebugPublishers() {
  result_img_pub_ =
      image_transport::create_publisher(this, "rune_detector/result_img");
}

void RuneDetectorNode::destroyDebugPublishers() { result_img_pub_.shutdown(); }

} // namespace rm_rune
#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(rm_rune::RuneDetectorNode)
