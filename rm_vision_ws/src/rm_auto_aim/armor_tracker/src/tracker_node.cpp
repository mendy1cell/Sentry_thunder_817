// Copyright 2022 Chen Jun
#include "armor_tracker/tracker_node.hpp"

#include <angles/angles.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include "armor_tracker/unscented_kalman_filter.hpp"

// STD
#include <cmath>
#include <memory>
#include <string>
#include <vector>

namespace rm_auto_aim {
ArmorTrackerNode::ArmorTrackerNode(const rclcpp::NodeOptions &options)
    : Node("armor_tracker", options) {
  RCLCPP_INFO(this->get_logger(), "Starting TrackerNode!");

  // Maximum allowable armor distance in the XOY plane
  max_armor_distance_ = this->declare_parameter("max_armor_distance", 10.0);

  // Maximum allowable armor normal pitch angle (reject horizontal plates)
  max_armor_pitch_ = this->declare_parameter("max_armor_pitch", 0.6);

  // Tracker
  double max_match_distance =
      this->declare_parameter("tracker.max_match_distance", 0.15);
  double max_match_yaw_diff =
      this->declare_parameter("tracker.max_match_yaw_diff", 1.0);
  double dz_lpf_alpha = this->declare_parameter("tracker.dz_lpf_alpha", 0.2);
  double dz_max_step = this->declare_parameter("tracker.dz_max_step", 0.012);
  tracker_ = std::make_unique<Tracker>(max_match_distance, max_match_yaw_diff,
                                       dz_lpf_alpha, dz_max_step);
  tracker_->tracking_thres =
      this->declare_parameter("tracker.tracking_thres", 5);
  lost_time_thres_ = this->declare_parameter("tracker.lost_time_thres", 0.3);
  lost_time_thres_outpost_ = this->declare_parameter("tracker.lost_time_thres_outpost", 0.5);
  lost_time_thres_balance_ = this->declare_parameter("tracker.lost_time_thres_balance", 0.4);
  max_prediction_duration_ =
      this->declare_parameter("tracker.max_prediction_duration", 0.3);
  max_dt_ = this->declare_parameter("tracker.max_dt", 1.0);
  auto nis_window_size = this->declare_parameter("tracker.nis_window_size", 50);
  auto nis_threshold = this->declare_parameter("tracker.nis_threshold", 9.49);
  auto nis_failure_rate =
      this->declare_parameter("tracker.nis_failure_rate_threshold", 0.4);
  auto nis_cooldown =
      this->declare_parameter("tracker.nis_cooldown_after_jump", 5);
  tracker_->nis_window_size_ = static_cast<size_t>(nis_window_size);
  tracker_->nis_threshold_ = nis_threshold;
  tracker_->nis_failure_rate_threshold_ = nis_failure_rate;
  tracker_->nis_cooldown_after_jump_ = nis_cooldown;

  // EKF
  // xa = x_armor, xc = x_robot_center
  // 11D state: xc(0) vxc(1) yc(2) vyc(3) za(4) vza(5) yaw(6) vyaw(7) r1(8)
  // r2(9) dz1(10) dz2(11) measurement: xa, ya, za, yaw f - Process function
  auto f = [this](const Eigen::VectorXd &x) {
    Eigen::VectorXd x_new = x;
    x_new(0) += x(1) * dt_;
    x_new(2) += x(3) * dt_;
    x_new(4) += x(5) * dt_;
    x_new(6) += x(7) * dt_;
    // r1(8), r2(9), dz(10) 是物理常量，预测时保持不变
    return x_new;
  };
  // J_f - Jacobian of process function (11x11)
  auto j_f = [this](const Eigen::VectorXd &) {
    Eigen::MatrixXd f(12, 12);
    // clang-format off
    f <<  1,   dt_, 0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
          0,   1,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
          0,   0,   1,   dt_, 0,   0,   0,   0,   0,   0,   0,   0,
          0,   0,   0,   1,   0,   0,   0,   0,   0,   0,   0,   0,
          0,   0,   0,   0,   1,   dt_, 0,   0,   0,   0,   0,   0,
          0,   0,   0,   0,   0,   1,   0,   0,   0,   0,   0,   0,
          0,   0,   0,   0,   0,   0,   1,   dt_, 0,   0,   0,   0,
          0,   0,   0,   0,   0,   0,   0,   1,   0,   0,   0,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   1,   0,   0,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   0,   1,   0,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   1,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   1;
    // clang-format on
    return f;
  };
  // h - Observation function (11 -> 4)
  // 根据 current_armor_pair_ 选择当前面的 r 和 z 偏移
  auto h = [this](const Eigen::VectorXd &x) {
    Eigen::VectorXd z(4);
    double xc = x(0), yc = x(2), yaw = x(6);
    int pair = tracker_->current_armor_pair_;
    double r = (pair == 0) ? x(8) : x(9);
    double z_offset = 0.0;
    if (pair == 1) { z_offset = x(10); }       // dz1
    else if (pair == 2) { z_offset = x(11); }  // dz2
    z(0) = xc - r * cos(yaw); // xa
    z(1) = yc - r * sin(yaw); // ya
    z(2) = x(4) + z_offset;   // za (+ dz if pair 1)
    z(3) = x(6);              // yaw
    return z;
  };
  // J_h - Jacobian of observation function (4x11)
  auto j_h = [this](const Eigen::VectorXd &x) {
    Eigen::MatrixXd h(4, 12);
    double yaw = x(6);
    int pair = tracker_->current_armor_pair_;
    double r = (pair == 0) ? x(8) : x(9);
    h.setZero();
    // clang-format off
    //       xc   v_xc yc   v_yc za   v_za yaw          v_yaw r1          r2          dz
    // xa:
    h(0, 0) = 1;
    h(0, 6) = r * sin(yaw);
    if (pair == 0) { h(0, 8) = -cos(yaw); } else { h(0, 9) = -cos(yaw); }
    // ya:
    h(1, 2) = 1;
    h(1, 6) = -r * cos(yaw);
    if (pair == 0) { h(1, 8) = -sin(yaw); } else { h(1, 9) = -sin(yaw); }
    // za:
    // dz 在 ArmorJump 时离散更新，不在常规 EKF update 中估计
    h(2, 4) = 1;
    // yaw:
    h(3, 6) = 1;
    // clang-format on
    return h;
  };
  // update_Q - process noise covariance matrix (11x11)
  s2qxyz_ = declare_parameter("ekf.sigma2_q_xyz", 20.0);
  s2qyaw_ = declare_parameter("ekf.sigma2_q_yaw", 100.0);
  s2qr_ = declare_parameter("ekf.sigma2_q_r", 1.0);
  auto u_q = [this]() {
    Eigen::MatrixXd q(12, 12);
    q.setZero();
    double t = dt_, x = s2qxyz_, y = s2qyaw_, r = s2qr_;

    // 自适应 Q：根据 |v_yaw| 动态调整 xyz 方向过程噪声
    // 目标高速旋转时，装甲板位置变化剧烈，需增大 Q 以信任观测
    // 目标静止时，位置变化平缓，减小 Q 以信任预测（更平滑）
    double v_yaw = tracker_->target_state(7);
    double abs_vyaw = std::abs(v_yaw);
    // 平滑缩放: 1.0 (静止) → 最高 k_max (高速旋转)
    // 使用 tanh 作为软开关，vyaw_thres 控制过渡带宽度
    constexpr double k_max = 5.0;      // 最大缩放倍数
    constexpr double vyaw_thres = 2.0; // v_yaw 过渡阈值 (rad/s)
    double k_xyz = 1.0 + (k_max - 1.0) * std::tanh(abs_vyaw / vyaw_thres);
    x *= k_xyz;

    double q_x_x = pow(t, 4) / 4 * x, q_x_vx = pow(t, 3) / 2 * x,
           q_vx_vx = pow(t, 2) * x;
    double q_y_y = pow(t, 4) / 4 * y, q_y_vy = pow(t, 3) / 2 * y,
           q_vy_vy = pow(t, 2) * y;
    double q_r = pow(t, 4) / 4 * r;
    // xc, v_xc
    q(0, 0) = q_x_x;
    q(0, 1) = q_x_vx;
    q(1, 0) = q_x_vx;
    q(1, 1) = q_vx_vx;
    // yc, v_yc
    q(2, 2) = q_x_x;
    q(2, 3) = q_x_vx;
    q(3, 2) = q_x_vx;
    q(3, 3) = q_vx_vx;
    // za, v_za
    q(4, 4) = q_x_x;
    q(4, 5) = q_x_vx;
    q(5, 4) = q_x_vx;
    q(5, 5) = q_vx_vx;
    // yaw, v_yaw
    q(6, 6) = q_y_y;
    q(6, 7) = q_y_vy;
    q(7, 6) = q_y_vy;
    q(7, 7) = q_vy_vy;
    // r1, r2 — 物理常量，用很小的过程噪声
    // dz 仅在 ArmorJump 中离散更新，此处不引入过程噪声
    q(8, 8) = q_r;
    q(9, 9) = q_r;
    q(10, 10) = 0.0;
    q(11, 11) = 0.0;
    return q;
  };
  // update_R - measurement noise covariance matrix
  // 噪声缩放改由 delta_angle 驱动（QD/sp_vision 思路）：
  // delta_angle = 装甲板法向 yaw 与视线方向(center_yaw)的夹角，
  // 目标侧转越大，PnP 测量越不可靠，位置测量应被降权。
  r_xyz_factor = declare_parameter("ekf.r_xyz_factor", 0.05);
  r_yaw = declare_parameter("ekf.r_yaw", 0.02);
  r_xy_delta_scale_ = declare_parameter("ekf.r_xy_delta_scale", 0.45);
  r_z_delta_scale_ = declare_parameter("ekf.r_z_delta_scale", 0.8);
  r_yaw_delta_scale_ = declare_parameter("ekf.r_yaw_delta_scale", 0.15);
  auto u_r = [this](const Eigen::VectorXd &z) {
    Eigen::DiagonalMatrix<double, 4> r;
    double x = r_xyz_factor;

    // 测量量 z = [xa, ya, za, yaw]（直角坐标）
    double center_yaw = std::atan2(z[1], z[0]);  // 视线方向
    double delta_angle =
      std::abs(angles::shortest_angular_distance(center_yaw, z[3]));

    double xy_scale = 1.0 + r_xy_delta_scale_ * std::log(delta_angle + 1.0);
    double z_scale = 1.0 + r_z_delta_scale_ * std::log(delta_angle + 1.0);
    double yaw_scale = 1.0 + r_yaw_delta_scale_ * std::log(delta_angle + 1.0);

    r.diagonal() << std::abs(x * z[0]) * xy_scale, std::abs(x * z[1]) * xy_scale,
        std::abs(x * z[2]) * z_scale, r_yaw * yaw_scale;
    return r;
  };
  // P - error estimate covariance matrix (11x11)
  Eigen::DiagonalMatrix<double, 12> p0;
  p0.setIdentity();
  std::string filter_type = this->declare_parameter("filter_type", "ekf");
  if (filter_type == "ukf") {
    double ukf_alpha = this->declare_parameter("ukf_alpha", 1e-3);
    double ukf_beta = this->declare_parameter("ukf_beta", 2.0);
    double ukf_kappa = this->declare_parameter("ukf_kappa", 0.0);
    tracker_->filter_ = UnscentedKalmanFilter{f, h, u_q, u_r,
                                              Eigen::MatrixXd(p0), ukf_alpha,
                                              ukf_beta, ukf_kappa};
  } else {
    tracker_->filter_ =
        ExtendedKalmanFilter{f, h, j_f, j_h, u_q, u_r, Eigen::MatrixXd(p0)};
  }

  // Reset tracker service
  using std::placeholders::_1;
  using std::placeholders::_2;
  using std::placeholders::_3;
  reset_tracker_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "/tracker/reset",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr response) {
        tracker_->tracker_state = Tracker::LOST;
        response->success = true;
        RCLCPP_INFO(this->get_logger(), "Tracker reset!");
        return;
      });

  // Subscriber with tf2 message_filter
  // tf2 relevant
  tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  // Create the timer interface before call to waitForTransform,
  // to avoid a tf2_ros::CreateTimerInterfaceException exception
  auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
      this->get_node_base_interface(), this->get_node_timers_interface());
  tf2_buffer_->setCreateTimerInterface(timer_interface);
  tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
  // subscriber and filter
  armors_sub_.subscribe(this, "/detector/armors", rmw_qos_profile_sensor_data);
  target_frame_ = this->declare_parameter("target_frame", "odom");
  tf2_filter_ = std::make_shared<tf2_filter>(
      armors_sub_, *tf2_buffer_, target_frame_, 10,
      this->get_node_logging_interface(), this->get_node_clock_interface(),
      std::chrono::duration<int>(1));
  // Register a callback with tf2_ros::MessageFilter to be called when
  // transforms are available
  tf2_filter_->registerCallback(&ArmorTrackerNode::armorsCallback, this);

  // Measurement publisher (for debug usage)
  info_pub_ = this->create_publisher<auto_aim_interfaces::msg::TrackerInfo>(
      "/tracker/info", 10);

  // Publisher
  target_pub_ = this->create_publisher<auto_aim_interfaces::msg::Target>(
      "/tracker/target", rclcpp::SensorDataQoS());

  // Visualization Marker Publisher
  // See http://wiki.ros.org/rviz/DisplayTypes/Marker
  position_marker_.ns = "position";
  position_marker_.type = visualization_msgs::msg::Marker::SPHERE;
  position_marker_.scale.x = position_marker_.scale.y =
      position_marker_.scale.z = 0.1;
  position_marker_.color.a = 1.0;
  position_marker_.color.g = 1.0;
  linear_v_marker_.type = visualization_msgs::msg::Marker::ARROW;
  linear_v_marker_.ns = "linear_v";
  linear_v_marker_.scale.x = 0.03;
  linear_v_marker_.scale.y = 0.05;
  linear_v_marker_.color.a = 1.0;
  linear_v_marker_.color.r = 1.0;
  linear_v_marker_.color.g = 1.0;
  angular_v_marker_.type = visualization_msgs::msg::Marker::ARROW;
  angular_v_marker_.ns = "angular_v";
  angular_v_marker_.scale.x = 0.03;
  angular_v_marker_.scale.y = 0.05;
  angular_v_marker_.color.a = 1.0;
  angular_v_marker_.color.b = 1.0;
  angular_v_marker_.color.g = 1.0;
  armor_marker_.ns = "armors";
  armor_marker_.type = visualization_msgs::msg::Marker::CUBE;
  armor_marker_.scale.x = 0.03;
  armor_marker_.scale.z = 0.125;
  armor_marker_.color.a = 1.0;
  armor_marker_.color.r = 1.0;
  marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/tracker/marker", 10);
}

void ArmorTrackerNode::armorsCallback(
    const auto_aim_interfaces::msg::Armors::SharedPtr armors_msg) {
  // Tranform armor position from image frame to world coordinate
  for (auto &armor : armors_msg->armors) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = armors_msg->header;
    ps.pose = armor.pose;
    try {
      armor.pose = tf2_buffer_->transform(ps, target_frame_).pose;
    } catch (const tf2::ExtrapolationException &ex) {
      RCLCPP_ERROR(get_logger(), "Error while transforming %s", ex.what());
      return;
    }
  }

  // Filter abnormal armors
  armors_msg->armors.erase(
      std::remove_if(armors_msg->armors.begin(), armors_msg->armors.end(),
                     [this](const auto_aim_interfaces::msg::Armor &armor) {
                       if (abs(armor.pose.position.z) > 1.2 ||
                           Eigen::Vector2d(armor.pose.position.x,
                                           armor.pose.position.y)
                                   .norm() > max_armor_distance_) {
                         return true;
                       }
                       // Reject horizontal plates (e.g. outpost top plate):
                       // compute armor normal pitch from quaternion
                       tf2::Quaternion q;
                       tf2::fromMsg(armor.pose.orientation, q);
                       tf2::Vector3 normal = tf2::quatRotate(q, tf2::Vector3(1, 0, 0));
                       double pitch = std::asin(-normal.z());
                       if (std::abs(pitch) > max_armor_pitch_) {
                         return true;
                       }
                       return false;
                     }),
      armors_msg->armors.end());

  // // ============ DEBUG: Log armor orientation in odom frame ============
  // for (const auto & armor : armors_msg->armors) {
  //   tf2::Quaternion q_odom(
  //     armor.pose.orientation.x, armor.pose.orientation.y,
  //     armor.pose.orientation.z, armor.pose.orientation.w);

  //   // Method 1: RPY (unreliable when roll≈90° → gimbal lock)
  //   double roll, pitch, yaw_rpy;
  //   tf2::Matrix3x3 rot(q_odom);
  //   rot.getRPY(roll, pitch, yaw_rpy);

  //   // Method 2: Extract armor normal (object x-axis) from rotation matrix
  //   // PnP 3D points have x=forward (armor normal), the first column of
  //   // R_odom_obj gives the normal direction in odom frame
  //   tf2::Vector3 obj_x(1, 0, 0);  // armor normal in object frame
  //   tf2::Vector3 normal_odom = tf2::quatRotate(q_odom, obj_x);
  //   double yaw_normal = std::atan2(normal_odom.y(), normal_odom.x());

  //   double px = armor.pose.position.x;
  //   double py = armor.pose.position.y;
  //   double pz = armor.pose.position.z;
  //   double geo_yaw = std::atan2(py, px);
  //   double dist = std::sqrt(px * px + py * py);

  //   constexpr double R2D = 180.0 / M_PI;
  //   RCLCPP_INFO(
  //     this->get_logger(),
  //     "[YAW_DBG] id=%s  pos=(%.3f,%.3f,%.3f)  "
  //     "RPY=(%.1f,%.1f,%.1f)  "
  //     "normal=(%.3f,%.3f,%.3f) yaw_normal=%.1f  "
  //     "geo_yaw=%.1f  normal-geo=%.1f  dist=%.3f",
  //     armor.number.c_str(), px, py, pz,
  //     roll * R2D, pitch * R2D, yaw_rpy * R2D,
  //     normal_odom.x(), normal_odom.y(), normal_odom.z(),
  //     yaw_normal * R2D,
  //     geo_yaw * R2D,
  //     angles::normalize_angle(yaw_normal - geo_yaw) * R2D,
  //     dist);
  // }
  // // ============ END DEBUG ============

  // Init message
  auto_aim_interfaces::msg::TrackerInfo info_msg;
  auto_aim_interfaces::msg::Target target_msg;
  rclcpp::Time time = armors_msg->header.stamp;
  target_msg.header.stamp = time;
  target_msg.header.frame_id = target_frame_;

  // Update tracker
  if (tracker_->tracker_state == Tracker::LOST) {
    tracker_->init(armors_msg);
    target_msg.tracking = false;
  } else {
    dt_ = (time - last_time_).seconds();

    // Large dt protection: reset tracker if inter-frame gap is abnormally large
    if (!is_first_frame_ && dt_ > max_dt_) {
      RCLCPP_WARN(get_logger(), "Large dt detected: %.3fs (max: %.3fs), resetting tracker", dt_, max_dt_);
      tracker_->tracker_state = Tracker::LOST;
      last_time_ = time;
      is_first_frame_ = false;
      return;
    }

    // Per-target-type lost threshold: outpost has larger blind zones (120° intervals)
    double effective_lost_time = lost_time_thres_;
    if (tracker_->tracked_armors_num == ArmorsNum::OUTPOST_3) {
      effective_lost_time = lost_time_thres_outpost_;
    } else if (tracker_->tracked_armors_num == ArmorsNum::BALANCE_2) {
      effective_lost_time = lost_time_thres_balance_;
    }
    tracker_->lost_thres = static_cast<int>(effective_lost_time / dt_);
    tracker_->update(armors_msg);

    // Publish Info
    info_msg.position_diff = tracker_->info_position_diff;
    info_msg.yaw_diff = tracker_->info_yaw_diff;
    info_msg.position.x = tracker_->measurement(0);
    info_msg.position.y = tracker_->measurement(1);
    info_msg.position.z = tracker_->measurement(2);
    info_msg.yaw = tracker_->measurement(3);
    info_pub_->publish(info_msg);

    if (tracker_->tracker_state == Tracker::DETECTING) {
      target_msg.tracking = false;
    } else if (tracker_->tracker_state == Tracker::TRACKING ||
               tracker_->tracker_state == Tracker::TEMP_LOST) {
      // TEMP_LOST: 继续输出预测状态，直到预测时长超限
      if (tracker_->tracker_state == Tracker::TEMP_LOST) {
        double prediction_duration = tracker_->lost_count_ * dt_;
        if (prediction_duration > max_prediction_duration_) {
          target_msg.tracking = false;
        } else {
          // 自适应预测：速度衰减 + 主动切板
          // camera_yaw = 从原点指向机器人中心的方向（即相机观测方向的反向）
          double camera_yaw =
              std::atan2(tracker_->target_state(2), tracker_->target_state(0));
          tracker_->applyAdaptivePrediction(dt_, camera_yaw);
          target_msg.tracking = true;
        }
      } else {
        target_msg.tracking = true;
      }

      if (target_msg.tracking) {
        // Fill target message
        const auto &state = tracker_->target_state;
        target_msg.id = tracker_->tracked_id;
        target_msg.armors_num = static_cast<int>(tracker_->tracked_armors_num);
        target_msg.position.x = state(0);
        target_msg.velocity.x = state(1);
        target_msg.position.y = state(2);
        target_msg.velocity.y = state(3);
        target_msg.position.z = state(4);
        target_msg.velocity.z = state(5);
        target_msg.yaw = state(6);
        target_msg.v_yaw = state(7);
        target_msg.radius_1 = tracker_->getCurrentR();
        target_msg.radius_2 = tracker_->getOtherR();
        target_msg.dz = tracker_->getDz();
        target_msg.dz2 = tracker_->getDz2();
      }
    }
  }

  last_time_ = time;
  is_first_frame_ = false;

  target_pub_->publish(target_msg);

  publishMarkers(target_msg);
}

void ArmorTrackerNode::publishMarkers(
    const auto_aim_interfaces::msg::Target &target_msg) {
  position_marker_.header = target_msg.header;
  linear_v_marker_.header = target_msg.header;
  angular_v_marker_.header = target_msg.header;
  armor_marker_.header = target_msg.header;

  visualization_msgs::msg::MarkerArray marker_array;
  if (target_msg.tracking) {
    double yaw = target_msg.yaw, r1 = target_msg.radius_1,
           r2 = target_msg.radius_2;
    double xc = target_msg.position.x, yc = target_msg.position.y,
           za = target_msg.position.z;
    double vx = target_msg.velocity.x, vy = target_msg.velocity.y,
           vz = target_msg.velocity.z;
    double dz = target_msg.dz;
    double dz2 = target_msg.dz2;

    position_marker_.action = visualization_msgs::msg::Marker::ADD;
    position_marker_.pose.position.x = xc;
    position_marker_.pose.position.y = yc;
    position_marker_.pose.position.z = za + dz / 2;

    linear_v_marker_.action = visualization_msgs::msg::Marker::ADD;
    linear_v_marker_.points.clear();
    linear_v_marker_.points.emplace_back(position_marker_.pose.position);
    geometry_msgs::msg::Point arrow_end = position_marker_.pose.position;
    arrow_end.x += vx;
    arrow_end.y += vy;
    arrow_end.z += vz;
    linear_v_marker_.points.emplace_back(arrow_end);

    angular_v_marker_.action = visualization_msgs::msg::Marker::ADD;
    angular_v_marker_.points.clear();
    angular_v_marker_.points.emplace_back(position_marker_.pose.position);
    arrow_end = position_marker_.pose.position;
    arrow_end.z += target_msg.v_yaw / M_PI;
    angular_v_marker_.points.emplace_back(arrow_end);

    armor_marker_.action = visualization_msgs::msg::Marker::ADD;
    armor_marker_.scale.y =
        tracker_->tracked_armor.type == "small" ? 0.135 : 0.23;
    bool is_current_pair = true;
    size_t a_n = target_msg.armors_num;
    geometry_msgs::msg::Point p_a;
    double r = 0;
    for (size_t i = 0; i < a_n; i++) {
      double tmp_yaw = yaw + i * (2 * M_PI / a_n);
      // Only 4 armors has 2 radius and height
      if (a_n == 4) {
        r = is_current_pair ? r1 : r2;
        p_a.z = za + (is_current_pair ? 0 : dz);
        is_current_pair = !is_current_pair;
      } else if (a_n == 3) {
        r = r1;
        if (i == 0) { p_a.z = za; }
        else if (i == 1) { p_a.z = za + dz; }
        else { p_a.z = za + dz2; }
      } else {
        r = r1;
        p_a.z = za;
      }
      p_a.x = xc - r * cos(tmp_yaw);
      p_a.y = yc - r * sin(tmp_yaw);

      armor_marker_.id = i;
      armor_marker_.pose.position = p_a;
      tf2::Quaternion q;
      q.setRPY(0, target_msg.id == "outpost" ? -0.26 : 0.26, tmp_yaw);
      armor_marker_.pose.orientation = tf2::toMsg(q);
      marker_array.markers.emplace_back(armor_marker_);
    }
  } else {
    position_marker_.action = visualization_msgs::msg::Marker::DELETE;
    linear_v_marker_.action = visualization_msgs::msg::Marker::DELETE;
    angular_v_marker_.action = visualization_msgs::msg::Marker::DELETE;

    armor_marker_.action = visualization_msgs::msg::Marker::DELETE;
    marker_array.markers.emplace_back(armor_marker_);
  }

  marker_array.markers.emplace_back(position_marker_);
  marker_array.markers.emplace_back(linear_v_marker_);
  marker_array.markers.emplace_back(angular_v_marker_);
  marker_pub_->publish(marker_array);
}

} // namespace rm_auto_aim

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable
// when its library is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm_auto_aim::ArmorTrackerNode)
