// Rune detector ROS2 node
// Adapted from FYT2024_vision rune_detector_node

#ifndef RUNE_DETECTOR_RUNE_DETECTOR_NODE_HPP_
#define RUNE_DETECTOR_RUNE_DETECTOR_NODE_HPP_

#include <algorithm>
#include <array>
#include <queue>
#include <string>
#include <vector>

#include <image_transport/image_transport.hpp>
#include <image_transport/publisher.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <opencv2/core.hpp>
#include <opencv2/opencv.hpp>

#include "auto_aim_interfaces/msg/rune_target.hpp"
#include "rune_detector/rune_detector.hpp"

namespace rm_rune {
class RuneDetectorNode : public rclcpp::Node {
public:
  RuneDetectorNode(const rclcpp::NodeOptions &options);

private:
  std::unique_ptr<RuneDetector> initDetector();

  void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr img_msg);
  void inferResultCallback(std::vector<RuneObject> &rune_objects,
                           int64_t timestamp_nanosec, const cv::Mat &img);

  void createDebugPublishers();
  void destroyDebugPublishers();

  void setModeCallback(
      const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
      std::shared_ptr<std_srvs::srv::SetBool::Response> response);

  // Dynamic Parameter
  rcl_interfaces::msg::SetParametersResult
  onSetParameters(std::vector<rclcpp::Parameter> parameters);
  rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr
      on_set_parameters_callback_handle_;

  // Image subscription
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;

  // Target publisher
  std::string frame_id_;
  rclcpp::Publisher<auto_aim_interfaces::msg::RuneTarget>::SharedPtr rune_pub_;

  // Enable/Disable Rune Detector
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr set_rune_mode_srv_;

  // Rune detector
  int requests_limit_;
  std::queue<std::future<bool>> detect_requests_;
  std::unique_ptr<RuneDetector> rune_detector_;

  // Rune params
  EnemyColor detect_color_;
  bool is_rune_;
  bool is_big_rune_;

  // For R tag detection
  bool detect_r_tag_;
  int binary_thresh_;

  // Debug information
  bool debug_;
  image_transport::Publisher result_img_pub_;
};
} // namespace rm_rune
#endif // RUNE_DETECTOR_RUNE_DETECTOR_NODE_HPP_
