#include <chrono>
#include <cmath>
#include <cv_bridge/cv_bridge.hpp>
#include <fmt/format.h>
#include <rmw/qos_profiles.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>

#include "armor_detector_openvino/detector_openvino_node.hpp"

namespace rm_auto_aim
{
namespace
{
ArmorObject restoreRoiArmor(const ArmorObject & obj, int roi_offset_x, int roi_offset_y)
{
    ArmorObject restored = obj;
    for (auto & pt : restored.pts) {
        pt.x += static_cast<float>(roi_offset_x);
        pt.y += static_cast<float>(roi_offset_y);
    }
    restored.rect.x += roi_offset_x;
    restored.rect.y += roi_offset_y;
    return restored;
}
}  // namespace

ArmorDetectorOpenvinoNode::ArmorDetectorOpenvinoNode(const rclcpp::NodeOptions & options)
: Node("armor_detector_openvino", options)
{
    std::cerr << "[DEBUG] Constructor started" << std::endl;
    RCLCPP_INFO(
    this->get_logger(), "Initializing armor_detector_openvino with intra-process communication %s",
    options.use_intra_process_comms() ? "enabled" : "disabled");

    detector_ = nullptr;
    std::cerr << "[DEBUG] About to call initDetector()" << std::endl;
    this->initDetector();
    std::cerr << "[DEBUG] initDetector() returned" << std::endl;
    if(!detector_){
        RCLCPP_ERROR(this->get_logger(), "Failed to initialize OpenVINO");
        std::cerr << "[ERROR] Failed to initialize OpenVINO" << std::endl;
        return;
    }
    rcl_interfaces::msg::ParameterDescriptor param_desc;
    param_desc.description = "0-RED, 1-BLUE";
    param_desc.integer_range.resize(1);
    param_desc.integer_range[0].from_value = 0;
    param_desc.integer_range[0].to_value = 1;
    detect_color_ = this->declare_parameter("detect_color", 0, param_desc);

    num_conf_threshold_ = this->declare_parameter("num_conf_threshold", 0.5);

    camera_name_ = this->declare_parameter("detector.camera_name", "camera");
    transport_type_ =
    this->declare_parameter("detector.subscribe_compressed", false) ? "compressed" : "raw";
    RCLCPP_INFO(
    this->get_logger(), "camera_name: %s, transport_type: %s", camera_name_.c_str(),
    transport_type_.c_str());
    // Debug mode handler
    RCLCPP_INFO(this->get_logger(), "Setup debug_mode handler");
    debug_mode_ = this->declare_parameter("debug_mode", false);
    if(debug_mode_){
        this->createDebugPublishers();
    }
    // Register debug mode param handler
    debug_param_sub_ = std::make_shared<rclcpp::ParameterEventHandler>(this);
    debug_param_handle_ = debug_param_sub_->add_parameter_callback(
        "debug_mode",
        [this](const rclcpp::Parameter & p) {
            debug_mode_ = p.as_bool();
            debug_mode_ ? createDebugPublishers() : destroyDebugPublishers();
        });
    RCLCPP_INFO(this->get_logger(), "Setup ROS subs pubs");
    //Armors publisher
    armors_pub_ = this->create_publisher<auto_aim_interfaces::msg::Armors>(
        "detector/armors", rclcpp::SensorDataQoS());

    // Visualization Marker
    armor_marker_.ns = "armors";
    armor_marker_.action = visualization_msgs::msg::Marker::ADD;
    armor_marker_.type = visualization_msgs::msg::Marker::CUBE;
    armor_marker_.scale.x = 0.05;
    armor_marker_.scale.z = 0.125;
    armor_marker_.color.a = 1.0;
    armor_marker_.color.g = 0.5;
    armor_marker_.color.b = 1.0;
    armor_marker_.lifetime = rclcpp::Duration::from_seconds(0.1);

    text_marker_.ns = "classification";
    text_marker_.action = visualization_msgs::msg::Marker::ADD;
    text_marker_.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text_marker_.scale.z = 0.1;
    text_marker_.color.a = 1.0;
    text_marker_.color.r = 1.0;
    text_marker_.color.g = 1.0;
    text_marker_.color.b = 1.0;
    text_marker_.lifetime = rclcpp::Duration::from_seconds(0.1);
    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("detector/marker", 10);

    
    //Camera_handler
    cam_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
        "/camera_info", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info){
         this->cam_info_ = std::make_shared<sensor_msgs::msg::CameraInfo>(*camera_info);
         this->roi_offset_x_ = static_cast<int>(this->cam_info_->roi.x_offset);
         this->roi_offset_y_ = static_cast<int>(this->cam_info_->roi.y_offset);
         this->measure_tool_ = std::make_unique<MonoMeasureTool>(
            std::vector<double>(this->cam_info_->k.begin(), this->cam_info_->k.end()),
            this->cam_info_->d);
        RCLCPP_INFO(
        this->get_logger(), "%s",
        fmt::format(
          "Camera intrinsic: {} \ncamera distortion: {}", fmt::join(this->cam_info_->k, " "),
          fmt::join(this->cam_info_->d, " "))
          .c_str());
        this->cam_info_sub_.reset();
    });

    img_sub_ = std::make_shared<image_transport::Subscriber>(image_transport::create_subscription(
        this, "/image_raw",
         std::bind(&ArmorDetectorOpenvinoNode::imgCallback, this, std::placeholders::_1),
         transport_type_, rmw_qos_profile_sensor_data));
    RCLCPP_INFO(this->get_logger(), "Subscribing to %s", img_sub_->getTopic().c_str());
    
    // Initialize FPS tracking
    last_fps_time_ = std::chrono::steady_clock::now();
    frame_count_ = 0;

    RCLCPP_INFO(this->get_logger(), "Initializing finished.");
}

ArmorDetectorOpenvinoNode::~ArmorDetectorOpenvinoNode()
{
    // 先停推理线程，再销毁publisher，避免关闭时崩溃
    if (detector_) {
        detector_->stop();
    }
}

void ArmorDetectorOpenvinoNode::initDetector()
{
    std::cerr << "[DEBUG] initDetector() started" << std::endl;
    auto pkg_path = ament_index_cpp::get_package_share_directory("armor_detector_openvino");

    //Set detector params
    auto model_path_param = this->declare_parameter("detector.model_path", "");
    auto device_type = this->declare_parameter("detector.device_type", "AUTO");
    float conf_threshold = this->declare_parameter("detector.confidence_threshold", 0.25);
    int top_k = this->declare_parameter("detector.top_k", 128);
    float nms_threshold = this->declare_parameter("detector.nms_threshold", 0.3);

    //重映射路径参数
    std::string model_path;
    if (model_path_param.find("package://") == 0){
        // Extract package name and relative path
        std::string package_path = model_path_param.substr(10); // Remove "package://"
        size_t slash_pos = package_path.find('/');
        if (slash_pos != std::string::npos){
            std::string package_name = package_path.substr(0, slash_pos);//获取包名
            std::string relative_path = package_path.substr(slash_pos);//获取相对路径
            try{
                auto package_share_path = ament_index_cpp::get_package_share_directory(package_name);
                model_path = package_share_path + relative_path;
            } catch(const std::exception & e){
                RCLCPP_ERROR(this->get_logger(), "Failed to resolve package path: %s", e.what());
                return;
            }
        } else {
            model_path = model_path_param;
        }
    } else {
        model_path = model_path_param;
    }
    RCLCPP_INFO(this->get_logger(), "Model path: %s", model_path.c_str());

    //Create detector
    detector_ = std::make_unique<DetectorOpenVino>(
        model_path, device_type, conf_threshold, top_k, nms_threshold, true);
    //Set  detect callback
    detector_->setCallback(std::bind(
        &ArmorDetectorOpenvinoNode::openvinoDetectCallback, this, std::placeholders::_1, 
        std::placeholders::_2, std::placeholders::_3, std::placeholders::_4));
}

void ArmorDetectorOpenvinoNode::imgCallback(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
{

 // Calculate FPS
  frame_count_++;
  auto now = std::chrono::steady_clock::now();
  auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_fps_time_).count();

  if (elapsed >= 1000) {
    current_fps_ = frame_count_ * 1000.0 / elapsed;
    RCLCPP_INFO(this->get_logger(), "Camera input FPS: %.1f Hz", current_fps_);
    frame_count_ = 0;
    last_fps_time_ = now;
  }


  auto timestamp = rclcpp::Time(msg->header.stamp);
  frame_id_ = msg->header.frame_id;

  // OpenVINO preprocessing is configured for BGR input tensors.
  auto img = cv_bridge::toCvShare(msg, "bgr8")->image;

  detector_->pushInput(img, timestamp.nanoseconds(), this->now().nanoseconds());

}

//推理后的处理
void ArmorDetectorOpenvinoNode::openvinoDetectCallback(
  const std::vector<ArmorObject> & objs, int64_t timestamp_nanosec, const cv::Mat & src_img,
  int64_t receive_time_nanosec)
{
    if (measure_tool_ == nullptr) {
    RCLCPP_WARN(this->get_logger(), "No camera_info receive yet.");
    return;
  }

    detect_color_ = this->get_parameter("detect_color").as_int();
  
    auto timestamp = rclcpp::Time(timestamp_nanosec);

    // Used to draw debug info
    cv::Mat debug_img;
    if (debug_mode_) {
        debug_img = src_img.clone();
    }
    
    auto_aim_interfaces::msg::Armors armors_msg;
    armors_msg.header.stamp = timestamp;
    armors_msg.header.frame_id = frame_id_;
    armor_marker_.header = text_marker_.header = armors_msg.header;
    
    armors_msg.armors.clear();
    marker_array_.markers.clear();
    armor_marker_.id = 0;
    text_marker_.id = 0;
    //0为识别红色装甲板
    for (auto & obj : objs) {
        if (detect_color_ == 0 && obj.color != ArmorColor::RED) {
        continue;
        } else if (detect_color_ == 1 && obj.color != ArmorColor::BLUE) {
        continue;
        }
        ArmorObject restored_obj = restoreRoiArmor(obj, roi_offset_x_, roi_offset_y_);

        // ── Geometric type-number consistency check ──
        // Compute aspect ratio from 4 keypoints.
        // Keypoint order: TL(0), BL(1), BR(2), TR(3)
        // "width" = average of top(TL-TR) and bottom(BL-BR) horizontal spans
        // "height" = average of left(TL-BL) and right(TR-BR) lightbar vertical spans
        double top_width = cv::norm(restored_obj.pts[0] - restored_obj.pts[3]);   // TL to TR
        double bot_width = cv::norm(restored_obj.pts[1] - restored_obj.pts[2]);   // BL to BR
        double left_height = cv::norm(restored_obj.pts[0] - restored_obj.pts[1]);  // TL to BL
        double right_height = cv::norm(restored_obj.pts[3] - restored_obj.pts[2]); // TR to BR

        double avg_width = (top_width + bot_width) * 0.5;
        double avg_height = (left_height + right_height) * 0.5;

        bool skip_this_obj = false;

        if (avg_height > 1.0 && avg_width > 1.0) {  // protect against degenerate keypoints
            double aspect_ratio = avg_width / avg_height;

            // Geometric classification:
            // Large armor (225mm x 54mm) → aspect ≈ 4.17 in 3D, projects to ~3.0+ in 2D
            // Small armor (132mm x 54mm) → aspect ≈ 2.44 in 3D, projects to <3.0 in 2D
            constexpr double LARGE_THRESHOLD = 3.0;
            constexpr double SMALL_THRESHOLD = 2.5;

            bool geometric_large = (aspect_ratio > LARGE_THRESHOLD);
            bool geometric_small = (aspect_ratio < SMALL_THRESHOLD);
            // 2.5 ~ 3.0 is ambiguous — pass through

            if (geometric_large) {
                // Large: only NO1 and BASE are valid
                if (
                    obj.number != ArmorNumber::NO1 && obj.number != ArmorNumber::BASE &&
                    obj.number != ArmorNumber::BASE_BIG) {
                    RCLCPP_DEBUG(this->get_logger(),
                        "Consistency reject: geometric large but number=%d, ratio=%.2f",
                        static_cast<int>(obj.number), aspect_ratio);
                    skip_this_obj = true;
                }
            } else if (geometric_small) {
                // Small: NO1 and BASE are invalid
                if (
                    obj.number == ArmorNumber::NO1 || obj.number == ArmorNumber::BASE ||
                    obj.number == ArmorNumber::BASE_BIG) {
                    RCLCPP_DEBUG(this->get_logger(),
                        "Consistency reject: geometric small but number=%d, ratio=%.2f",
                        static_cast<int>(obj.number), aspect_ratio);
                    skip_this_obj = true;
                }
            }
        }

        // ── Low confidence filter ──
        if (!skip_this_obj && obj.num_conf < num_conf_threshold_) {
            RCLCPP_DEBUG(this->get_logger(),
                "Confidence reject: num_conf=%.3f < threshold=%.3f",
                obj.num_conf, num_conf_threshold_);
            skip_this_obj = true;
        }

        if (skip_this_obj) continue;

        auto_aim_interfaces::msg::Armor armor;
        cv::Point3f target_position;
        cv::Mat target_rvec;
        std::string armor_type;

        if (!measure_tool_->calcArmorTarget(restored_obj, target_position, target_rvec, armor_type)) {
        RCLCPP_WARN(this->get_logger(), "Calc target failed.");
        continue;
        }

        cv::Mat rot_mat;
        //罗德里格斯公式函数，用于将3x1的旋转向量转化成3x3的旋转矩阵
        cv::Rodrigues(target_rvec, rot_mat);
        tf2::Matrix3x3 tf_rot_mat(
        rot_mat.at<double>(0, 0), rot_mat.at<double>(0, 1), rot_mat.at<double>(0, 2),
        rot_mat.at<double>(1, 0), rot_mat.at<double>(1, 1), rot_mat.at<double>(1, 2),
        rot_mat.at<double>(2, 0), rot_mat.at<double>(2, 1), rot_mat.at<double>(2, 2));
        tf2::Quaternion tf_quaternion;
        tf_rot_mat.getRotation(tf_quaternion);

        armor.number = K_ARMOR_NAMES[static_cast<int>(obj.number)];
        armor.type = armor_type;
        armor.pose.position.x = target_position.x;
        armor.pose.position.y = target_position.y;
        armor.pose.position.z = target_position.z;
        armor.pose.orientation.x = tf_quaternion.x();
        armor.pose.orientation.y = tf_quaternion.y();
        armor.pose.orientation.z = tf_quaternion.z();
        armor.pose.orientation.w = tf_quaternion.w();

        armor.distance_to_image_center = measure_tool_->calcDistanceToCenter(restored_obj); 
      
        // Fill the markers
        armor_marker_.id++;
        armor_marker_.scale.y = armor.type == "small" ? 0.135 : 0.23;
        armor_marker_.pose = armor.pose;

        armors_msg.armors.emplace_back(armor);
        marker_array_.markers.emplace_back(armor_marker_);
        marker_array_.markers.emplace_back(text_marker_);

        publishMarkers(objs.empty());

        if (debug_mode_) {
            if (debug_img.empty()) {
                // Avoid debug_mode change in processing
                continue;
            }
        
        
            for (size_t i = 0; i < 4; ++i) {
            cv::line(debug_img, obj.pts[i], obj.pts[(i + 1) % 4], cv::Scalar(255, 48, 48), 2);
            }

            std::string armor_color;
            switch (obj.color) {
                case ArmorColor::BLUE:
                armor_color = "B";
                break;
                case ArmorColor::RED:
                armor_color = "R";
                break;
                case ArmorColor::NONE:
                armor_color = "N";
                break;
                case ArmorColor::PURPLE:
                armor_color = "P";
                break;
                default:
                armor_color = "UNKNOWN";
                break;
            }
            std::string armor_key = fmt::format("{} {}", armor_color, static_cast<int>(obj.number));
            cv::putText(
                debug_img, armor_key, cv::Point2i(obj.pts[0]), cv::FONT_HERSHEY_SIMPLEX, 0.8,
                cv::Scalar(0, 255, 255), 2);            
        }
    }

    armors_pub_->publish(armors_msg);

    if (debug_mode_) {
        if (debug_img.empty()) {
        // Avoid debug_mode change in processing
        return;
        }

        // Draw optical center (cx, cy) from camera intrinsics, which is the x=0/y=0 reference.
        const cv::Point2i optical_center(
        static_cast<int>(std::lround(cam_info_->k[2] - roi_offset_x_)),
        static_cast<int>(std::lround(cam_info_->k[5] - roi_offset_y_)));
        cv::circle(debug_img, optical_center, 5, cv::Scalar(255, 0, 0), 2);

        // Draw geometric image center for quick visual comparison.
        const cv::Point2i image_center(
        static_cast<int>(std::lround(cam_info_->width / 2.0)),
        static_cast<int>(std::lround(cam_info_->height / 2.0)));
        cv::circle(debug_img, image_center, 4, cv::Scalar(0, 255, 0), 1);
        
        auto end = this->get_clock()->now();
        auto total_duration = end.seconds() - timestamp.seconds();
        auto transport_duration = (receive_time_nanosec - timestamp_nanosec) / 1e9;
        auto inference_duration = (end.nanoseconds() - receive_time_nanosec) / 1e9;

        std::string latency_text = fmt::format("Total: {:.3f}ms Trans: {:.3f}ms Infer: {:.3f}ms", 
            total_duration * 1000, transport_duration * 1000, inference_duration * 1000);
        
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "%s", latency_text.c_str());

        cv::putText(
        debug_img, latency_text, cv::Point2i(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8,
        cv::Scalar(0, 255, 255), 2);

        try {
        debug_img_pub_.publish(cv_bridge::CvImage(armors_msg.header, "bgr8", debug_img).toImageMsg());

        } catch (const std::exception &) {
            // Publisher may be invalid during shutdown
        }
    }

}

void ArmorDetectorOpenvinoNode::publishMarkers(bool is_empty)
{
  using Marker = visualization_msgs::msg::Marker;

  if (is_empty) {
    visualization_msgs::msg::MarkerArray delete_markers;

    Marker armor_delete_marker;
    armor_delete_marker.action = Marker::DELETEALL;
    armor_delete_marker.ns = "armors";
    armor_delete_marker.header.stamp = this->now();
    delete_markers.markers.push_back(armor_delete_marker);

    Marker text_delete_marker;
    text_delete_marker.action = Marker::DELETEALL;
    text_delete_marker.ns = "classification";
    text_delete_marker.header.stamp = this->now();
    delete_markers.markers.push_back(text_delete_marker);
  } else {
    marker_pub_->publish(marker_array_);
  }
}

void ArmorDetectorOpenvinoNode::createDebugPublishers()
{
    debug_img_pub_ = image_transport::create_publisher(this, "detector/debug_img");
    number_img_pub_ = image_transport::create_publisher(this, "detector/number_img");
}

void ArmorDetectorOpenvinoNode::destroyDebugPublishers()
{
    debug_img_pub_.shutdown();
    number_img_pub_.shutdown();
}


}  // namespace rm_auto_aim

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(rm_auto_aim::ArmorDetectorOpenvinoNode)
