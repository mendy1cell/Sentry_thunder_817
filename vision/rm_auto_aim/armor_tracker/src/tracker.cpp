// Copyright 2022 Chen Jun

#include "armor_tracker/tracker.hpp"

#include <algorithm>
#include <angles/angles.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/convert.h>

#include <rclcpp/logger.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// STD
#include <cfloat>
#include <cmath>
#include <memory>
#include <string>

namespace rm_auto_aim {
Tracker::Tracker(double max_match_distance, double max_match_yaw_diff,
                 double dz_lpf_alpha, double dz_max_step)
    : tracker_state(LOST), tracked_id(std::string("")),
      measurement(Eigen::VectorXd::Zero(4)),
      target_state(Eigen::VectorXd::Zero(12)),
      max_match_distance_(max_match_distance),
      max_match_yaw_diff_(max_match_yaw_diff), dz_lpf_alpha_(dz_lpf_alpha),
      dz_max_step_(dz_max_step) {}

void Tracker::init(const Armors::SharedPtr &armors_msg) {
  if (armors_msg->armors.empty()) {
    return;
  }

  // Simply choose the armor that is closest to image center
  double min_distance = DBL_MAX;
  tracked_armor = armors_msg->armors[0];
  for (const auto &armor : armors_msg->armors) {
    if (armor.distance_to_image_center < min_distance) {
      min_distance = armor.distance_to_image_center;
      tracked_armor = armor;
    }
  }

  initEKF(tracked_armor);
  RCLCPP_DEBUG(rclcpp::get_logger("armor_tracker"), "Init EKF!");

  tracked_id = tracked_armor.number;
  number_vote_buffer_.clear();
  number_vote_buffer_.push_back(tracked_id);
  tracker_state = DETECTING;

  updateArmorsNum(tracked_armor);
}

void Tracker::update(const Armors::SharedPtr &armors_msg) {
  // KF predict
  Eigen::VectorXd ekf_prediction = filterPredict();
  RCLCPP_DEBUG(rclcpp::get_logger("armor_tracker"), "EKF predict");

  bool matched = false;
  bool normal_update = false;
  // Use KF prediction as default target state if no matched armor is found
  target_state = ekf_prediction;

  if (!armors_msg->armors.empty()) {
    // Find the best matching armor with the same id
    std::vector<Armor> same_id_armors;
    int same_id_armors_count = 0;
    auto predicted_position = getArmorPositionFromState(ekf_prediction);
    double min_position_diff = DBL_MAX;
    double min_yaw_diff = DBL_MAX;
    for (const auto &armor : armors_msg->armors) {
      if (armor.number == tracked_id) {
        same_id_armors.push_back(armor);
        same_id_armors_count++;

        auto p = armor.pose.position;
        Eigen::Vector3d position_vec(p.x, p.y, p.z);
        double position_diff = (predicted_position - position_vec).norm();

        // 只读计算 yaw_diff，不修改 last_yaw_
        tf2::Quaternion tf_q;
        tf2::fromMsg(armor.pose.orientation, tf_q);
        //法线法求yaw角，只需要考虑
        tf2::Vector3 normal_odom = tf2::quatRotate(tf_q, tf2::Vector3(1, 0, 0));
        double bare_yaw = std::atan2(normal_odom.y(), normal_odom.x());
        double peeked_yaw =
            last_yaw_ + angles::shortest_angular_distance(last_yaw_, bare_yaw);
        double curr_yaw_diff = std::abs(peeked_yaw - ekf_prediction(6));

        // 以 yaw_diff 为主排序，yaw 相近时用 position_diff 区分，那就要考虑其他的lock的多余性了，只有ekf严重迟滞的时候
        if (curr_yaw_diff < min_yaw_diff ) {
          min_yaw_diff = curr_yaw_diff;
          min_position_diff = position_diff;
          tracked_armor = armor;
        }
      }
    }

    // Store tracker info
    info_position_diff = min_position_diff;
    info_yaw_diff = min_yaw_diff;

    if (min_position_diff < max_match_distance_ &&
        min_yaw_diff < max_match_yaw_diff_) {
      // 正常匹配：yaw 和 position 都在阈值内
      matched = true;
      // Number voting: push matched armor's number, update tracked_id by majority vote
      number_vote_buffer_.push_back(tracked_armor.number);
      if (number_vote_buffer_.size() > static_cast<size_t>(kNumberVoteWindow)) {
        number_vote_buffer_.pop_front();
      }
      tracked_id = getVotedNumber();
      auto p = tracked_armor.pose.position;
      double measured_yaw = orientationToYaw(tracked_armor.pose.orientation);
      measurement = Eigen::Vector4d(p.x, p.y, p.z, measured_yaw);
      target_state = filterUpdate(measurement);
      normal_update = true;
      RCLCPP_DEBUG(rclcpp::get_logger("armor_tracker"), "EKF update");
    } else if (same_id_armors_count == 1 &&
               min_yaw_diff > max_match_yaw_diff_) {
      // 只有当只有一块板被识别时，才允许跳板
      // yaw 跳变 → 目标旋转换面，执行 ArmorJump
      // 不限制 same_id_armors_count，双板可见时也允许跳板
      handleArmorJump(tracked_armor);
      matched = true;
    } else {
      RCLCPP_WARN(rclcpp::get_logger("armor_tracker"),
                  "No matched armor found!");
    }

    // Try geometric radius locking when two same-id armors are visible.
    tryLockRadiusWithDualArmors(same_id_armors, matched);
  }

  // Keep r fixed after lock to prevent drift from EKF coupling terms.
  if (r_locked_) {
    if (current_armor_pair_ == 0) {
      target_state(8) = locked_r_current_;
      target_state(9) = locked_r_other_;
    } else {
      target_state(9) = locked_r_current_;
      target_state(8) = locked_r_other_;
    }
    filterSetState(target_state);
  }

  // 限制半径发散: r1(8) 和 r2(9) 都 clamp 到合理范围
  bool state_clamped = false;
  for (int i : {8, 9}) {
    if (target_state(i) < 0.12) {
      target_state(i) = 0.12;
      state_clamped = true;
    } else if (target_state(i) > 0.3) {
      target_state(i) = 0.3;
      state_clamped = true;
    }
  }
  if (state_clamped) {
    filterSetState(target_state);
  }



  // NIS divergence detection (after normal update, during TRACKING/TEMP_LOST)
  if (normal_update &&
      (tracker_state == TRACKING || tracker_state == TEMP_LOST ||
       tracker_state == DETECTING)) {
    double nis = filterGetLastNIS();
    if (nis_cooldown_counter_ > 0) {
      nis_cooldown_counter_--;
    } else {
      nis_window_.push_back(nis > nis_threshold_);
      if (nis_window_.size() > nis_window_size_) {
        nis_window_.pop_front();
      }
      if (nis_window_.size() == nis_window_size_) {
        size_t failures = 0;
        for (bool failure : nis_window_) {
          if (failure) {
            failures++;
          }
        }
        double failure_rate = static_cast<double>(failures) / nis_window_size_;
        if (failure_rate > nis_failure_rate_threshold_) {
          RCLCPP_WARN(rclcpp::get_logger("armor_tracker"),
                      "NIS divergence detected! failure_rate=%.2f "
                      "(threshold=%.2f), resetting to LOST",
                      failure_rate, nis_failure_rate_threshold_);
          tracker_state = LOST;
          number_vote_buffer_.clear();
          nis_window_.clear();
          return;
        }
      }
    }
  }

  // Tracking state machine
  if (tracker_state == DETECTING) {
    if (matched) {
      detect_count_++;
      if (detect_count_ > tracking_thres) {
        detect_count_ = 0;
        tracker_state = TRACKING;
      }
    } else {
      detect_count_ = 0;
      tracker_state = LOST;
    }
  } else if (tracker_state == TRACKING) {
    if (!matched) {
      tracker_state = TEMP_LOST;
      lost_count_++;
    }
  } else if (tracker_state == TEMP_LOST) {
    if (!matched) {
      lost_count_++;
      if (lost_count_ > lost_thres) {
        lost_count_ = 0;
        tracker_state = LOST;
      }
    } else {
      tracker_state = TRACKING;
      lost_count_ = 0;
    }
  }

  // Clear voting buffer on lost
  if (tracker_state == LOST && !number_vote_buffer_.empty()) {
    number_vote_buffer_.clear();
  }
}

std::string Tracker::getVotedNumber() const {
  if (number_vote_buffer_.empty()) {
    return tracked_id;  // fallback
  }

  std::unordered_map<std::string, int> counts;
  for (const auto & num : number_vote_buffer_) {
    counts[num]++;
  }

  std::string best_num = number_vote_buffer_.back();  // start with most recent
  int best_count = 0;
  for (const auto & pair : counts) {
    if (pair.second > best_count ||
        (pair.second == best_count && pair.first == number_vote_buffer_.back())) {
      best_count = pair.second;
      best_num = pair.first;
    }
  }
  return best_num;
}

void Tracker::initEKF(const Armor &a) {
  double xa = a.pose.position.x;
  double ya = a.pose.position.y;
  double za = a.pose.position.z;
  last_yaw_ = 0;
  current_armor_pair_ = 0;
  double yaw = orientationToYaw(a.pose.orientation);

  // Set initial position at 0.26m behind the target
  target_state = Eigen::VectorXd::Zero(12);
  double r = 0.26;
  double xc = xa + r * cos(yaw);
  double yc = ya + r * sin(yaw);
  // 11D: xc, vxc, yc, vyc, za, vza, yaw, vyaw, r1, r2, dz
  target_state << xc, 0, yc, 0, za, 0, yaw, 0, r, r, 0, 0;

  // Reset geometric lock state when tracker re-inits.
  r_locked_ = false;
  r_sample_count_ = 0;
  r_current_sum_ = 0.0;
  r_other_sum_ = 0.0;
  locked_r_current_ = r;
  locked_r_other_ = r;

  filterSetState(target_state);
}

void Tracker::updateArmorsNum(const Armor &armor) {
  if (armor.type == "large" &&
      (tracked_id == "3" || tracked_id == "4" || tracked_id == "5")) {
    tracked_armors_num = ArmorsNum::BALANCE_2;
  } else if (tracked_id == "outpost") {
    tracked_armors_num = ArmorsNum::OUTPOST_3;
  } else {
    tracked_armors_num = ArmorsNum::NORMAL_4;
  }
}

void Tracker::handleArmorJump(const Armor &current_armor) {
  double yaw = orientationToYaw(current_armor.pose.orientation);
  target_state(6) = yaw;
  updateArmorsNum(current_armor);
  // 4 板目标：翻转 current_armor_pair_ 并用跳板时刻的观测离散更新 dz
  if (tracked_armors_num == ArmorsNum::NORMAL_4) {
    const int prev_pair = current_armor_pair_;
    const double measured_z = current_armor.pose.position.z;
    const double old_za = target_state(4);
    const double old_dz = target_state(10);

    current_armor_pair_ ^= 1;

    // 状态语义：pair0 的装甲 z = za，pair1 的装甲 z = za + dz。
    double measured_dz = old_dz;
    if (prev_pair == 0 && current_armor_pair_ == 1) {
      // 观测到另一面（pair1），用相对高度估计 dz。
      measured_dz = measured_z - old_za;
    } else if (prev_pair == 1 && current_armor_pair_ == 0) {
      // 回到 pair0，当前观测直接作为 za，并保持另一面的绝对高度连续。
      target_state(4) = measured_z;
      measured_dz = (old_za + old_dz) - measured_z;
    }

    // Suppress jump-induced z jitter: low-pass dz and clamp each jump step.
    measured_dz = std::clamp(measured_dz, -0.15, 0.15);
    const double alpha = std::clamp(dz_lpf_alpha_, 0.0, 1.0);
    const double blended_dz = alpha * measured_dz + (1.0 - alpha) * old_dz;
    const double delta_dz =
        std::clamp(blended_dz - old_dz, -dz_max_step_, dz_max_step_);
    target_state(10) = old_dz + delta_dz;

    // 约束 dz，避免偶发识别异常导致高度差发散。
    if (target_state(10) > 0.15) {
      target_state(10) = 0.15;
    } else if (target_state(10) < -0.15) {
      target_state(10) = -0.15;
    }
  }
  else if (tracked_armors_num == ArmorsNum::OUTPOST_3) {
    const double measured_z = current_armor.pose.position.z;
    const double old_dz1 = target_state(10);
    const double old_dz2 = target_state(11);

    double yaw_diff = yaw - target_state(6);
    if (yaw_diff > 0) {
      current_armor_pair_ = (current_armor_pair_ + 1) % 3;
    } else {
      current_armor_pair_ = (current_armor_pair_ + 2) % 3;
    }

    if (current_armor_pair_ == 0) {
      target_state(4) = measured_z;
    } else if (current_armor_pair_ == 1) {
      double measured_dz1 = measured_z - target_state(4);
      measured_dz1 = std::clamp(measured_dz1, -0.15, 0.15);
      if (std::abs(old_dz1) < 1e-6) {
        // First observation: direct assign for fast convergence
        target_state(10) = measured_dz1;
      } else {
        // Subsequent observations: LPF for stability
        const double alpha = std::clamp(dz_lpf_alpha_, 0.0, 1.0);
        const double blended = alpha * measured_dz1 + (1.0 - alpha) * old_dz1;
        const double delta = std::clamp(blended - old_dz1, -dz_max_step_, dz_max_step_);
        target_state(10) = old_dz1 + delta;
      }
      target_state(10) = std::clamp(target_state(10), -0.15, 0.15);
    } else {
      double measured_dz2 = measured_z - target_state(4);
      measured_dz2 = std::clamp(measured_dz2, -0.15, 0.15);
      if (std::abs(old_dz2) < 1e-6) {
        // First observation: direct assign for fast convergence
        target_state(11) = measured_dz2;
      } else {
        // Subsequent observations: LPF for stability
        const double alpha = std::clamp(dz_lpf_alpha_, 0.0, 1.0);
        const double blended = alpha * measured_dz2 + (1.0 - alpha) * old_dz2;
        const double delta = std::clamp(blended - old_dz2, -dz_max_step_, dz_max_step_);
        target_state(11) = old_dz2 + delta;
      }
      target_state(11) = std::clamp(target_state(11), -0.15, 0.15);
    }
  }
  RCLCPP_WARN(rclcpp::get_logger("armor_tracker"), "Armor jump! pair=%d",
              current_armor_pair_);

  // If position difference is larger than max_match_distance_,
  // take this case as the ekf diverged, reset the state
  auto p = current_armor.pose.position;
  Eigen::Vector3d current_p(p.x, p.y, p.z);
  Eigen::Vector3d infer_p = getArmorPositionFromState(target_state);
  if ((current_p - infer_p).norm() > max_match_distance_) {
    double r = getCurrentR();
    target_state(0) = p.x + r * cos(yaw); // xc
    target_state(1) = 0;                  // vxc
    target_state(2) = p.y + r * sin(yaw); // yc
    target_state(3) = 0;                  // vyc
    // za 始终定义为 pair0 的高度
    if (current_armor_pair_ == 0) {
      target_state(4) = p.z;
    } else if (current_armor_pair_ == 1) {
      target_state(4) = p.z - target_state(10);
    } else {
      target_state(4) = p.z - target_state(11);
    }
    target_state(5) = 0; // vza
    RCLCPP_ERROR(rclcpp::get_logger("armor_tracker"), "Reset State!");
  }

  filterSetState(target_state);
  // Only reset P for yaw(6) — NOT v_yaw(7)!
  filterResetPartialP({6}, 1.0);
  // Reset P(za) only when za was directly reassigned during jump
  if (tracked_armors_num == ArmorsNum::NORMAL_4) {
    filterResetPartialP({4}, 1.0);
  } else if (tracked_armors_num == ArmorsNum::OUTPOST_3 &&
             current_armor_pair_ == 0) {
    // Only reset when jumping back to plate 0 (za = measured_z)
    // For plate 1/2, za is unchanged — resetting P would let inaccurate dz pollute za
    filterResetPartialP({4}, 1.0);
  }

  // Build measurement from jumped armor and do in-place EKF update
  // so that yaw is corrected on this frame (not delayed to the next)
  double measured_yaw = orientationToYaw(current_armor.pose.orientation);
  auto pa = current_armor.pose.position;
  measurement = Eigen::Vector4d(pa.x, pa.y, pa.z, measured_yaw);
  target_state = filterUpdateFromState(measurement);

  number_vote_buffer_.push_back(current_armor.number);
  if (number_vote_buffer_.size() > static_cast<size_t>(kNumberVoteWindow)) {
    number_vote_buffer_.pop_front();
  }
  nis_cooldown_counter_ = nis_cooldown_after_jump_;
}

double Tracker::orientationToYaw(const geometry_msgs::msg::Quaternion &q) {
  // Extract yaw from the armor normal direction instead of getRPY().
  // PnP 3D points define x=forward (armor normal), y=up, z=right.
  // getRPY() gives unreliable yaw when roll≈90° (gimbal lock).
  // Instead, rotate the object x-axis by the quaternion to get the
  // armor normal in odom frame, then compute yaw from its xy projection.
  tf2::Quaternion tf_q;
  tf2::fromMsg(q, tf_q);
  tf2::Vector3 normal_odom = tf2::quatRotate(tf_q, tf2::Vector3(1, 0, 0));
  double yaw = std::atan2(normal_odom.y(), normal_odom.x());
  // Make yaw change continuous (-pi~pi to -inf~inf)
  yaw = last_yaw_ + angles::shortest_angular_distance(last_yaw_, yaw);
  last_yaw_ = yaw;
  return yaw;
}

double Tracker::orientationToYawReadonly(
    const geometry_msgs::msg::Quaternion &q) const {
  tf2::Quaternion tf_q;
  tf2::fromMsg(q, tf_q);
  tf2::Vector3 normal_odom = tf2::quatRotate(tf_q, tf2::Vector3(1, 0, 0));
  double raw_yaw = std::atan2(normal_odom.y(), normal_odom.x());
  // Unwrap around current yaw reference, without modifying last_yaw_.
  return last_yaw_ + angles::shortest_angular_distance(last_yaw_, raw_yaw);
}

void Tracker::tryLockRadiusWithDualArmors(
    const std::vector<Armor> &same_id_armors, bool matched) {
  if (r_locked_ || !matched || tracked_armors_num != ArmorsNum::NORMAL_4 ||
      same_id_armors.size() != 2) {
    return;
  }

  const auto &a = same_id_armors[0];
  const auto &b = same_id_armors[1];

  const double yaw_a = orientationToYawReadonly(a.pose.orientation);
  const double yaw_b = orientationToYawReadonly(b.pose.orientation);

  // Only use adjacent armor pair (~90 deg); opposite pair (~180 deg) is
  // ill-conditioned.
  const double yaw_gap =
      std::abs(angles::shortest_angular_distance(yaw_a, yaw_b));
  if (yaw_gap < 1.2 || yaw_gap > 1.9) {
    return;
  }

  const double ca = std::cos(yaw_a), sa = std::sin(yaw_a);
  const double cb = std::cos(yaw_b), sb = std::sin(yaw_b);
  const double det = ca * sb - sa * cb; // sin(yaw_b - yaw_a)
  if (std::abs(det) < 0.3) {
    return;
  }

  // From model:
  // xa = xc - r_a cos(yaw_a), xb = xc - r_b cos(yaw_b)
  // => r_a cos(yaw_a) - r_b cos(yaw_b) = xb - xa
  // similarly for y: r_a sin(yaw_a) - r_b sin(yaw_b) = yb - ya
  const double dx = b.pose.position.x - a.pose.position.x;
  const double dy = b.pose.position.y - a.pose.position.y;

  // Solve linear system:
  // r_a cos(yaw_a) - r_b cos(yaw_b) = dx
  // r_a sin(yaw_a) - r_b sin(yaw_b) = dy
  const double r_a = (dx * sb - dy * cb) / det;
  const double r_b = (dx * sa - dy * ca) / det;

  if (r_a < 0.12 || r_a > 0.4 || r_b < 0.12 || r_b > 0.4) {
    return;
  }

  // Determine which observed armor corresponds to current pair by yaw
  // proximity.
  const double d_a =
      std::abs(angles::shortest_angular_distance(target_state(6), yaw_a));
  const double d_b =
      std::abs(angles::shortest_angular_distance(target_state(6), yaw_b));
  const double r_current = (d_a <= d_b) ? r_a : r_b;
  const double r_other = (d_a <= d_b) ? r_b : r_a;

  r_current_sum_ += r_current;
  r_other_sum_ += r_other;
  r_sample_count_++;

  if (r_sample_count_ < kRadiusLockSamples) {
    return;
  }

  locked_r_current_ = r_current_sum_ / static_cast<double>(r_sample_count_);
  locked_r_other_ = r_other_sum_ / static_cast<double>(r_sample_count_);

  if (current_armor_pair_ == 0) {
    target_state(8) = locked_r_current_;
    target_state(9) = locked_r_other_;
  } else {
    target_state(9) = locked_r_current_;
    target_state(8) = locked_r_other_;
  }
  filterSetState(target_state);
  r_locked_ = true;

  RCLCPP_INFO(rclcpp::get_logger("armor_tracker"),
              "Radius locked: current=%.3f other=%.3f from %d samples",
              locked_r_current_, locked_r_other_, r_sample_count_);
}

Eigen::Vector3d Tracker::getArmorPositionFromState(const Eigen::VectorXd &x) {
  // Calculate predicted position of the current armor
  // 根据 current_armor_pair_ 选择 r 和 z 偏移
  double xc = x(0), yc = x(2), za = x(4);
  double yaw = x(6);
  double r;
  if (tracked_armors_num == ArmorsNum::OUTPOST_3) {
    r = x(8);  // OUTPOST_3: uniform radius
  } else {
    r = (current_armor_pair_ == 0) ? x(8) : x(9);
  }
  double z_offset = 0.0;
  if (current_armor_pair_ == 1) { z_offset = x(10); }
  else if (current_armor_pair_ == 2) { z_offset = x(11); }
  double xa = xc - r * cos(yaw);
  double ya = yc - r * sin(yaw);
  return Eigen::Vector3d(xa, ya, za + z_offset);
}

void Tracker::applyAdaptivePrediction(double dt, double camera_yaw) {
  // 自适应速度衰减策略
  double vx = target_state(1), vy = target_state(3);
  double v_xy = std::sqrt(vx * vx + vy * vy);
  double abs_vyaw = std::abs(target_state(7));

  constexpr double v_xy_thresh = 0.15; // m/s
  constexpr double vyaw_thresh = 0.5;  // rad/s
  constexpr double xy_decay = 0.95;    // 平移速度逐帧衰减
  constexpr double z_decay = 0.90;     // z方向速度更快衰减

  if (v_xy < v_xy_thresh && abs_vyaw < vyaw_thresh) {
    // 静止：冻结所有速度
    target_state(1) = 0; // vxc
    target_state(3) = 0; // vyc
    target_state(5) = 0; // vza
    // v_yaw(7) 也置零
    target_state(7) = 0;
  } else {
    // 平移速度逐帧衰减，防止线性发散
    target_state(1) *= xy_decay;
    target_state(3) *= xy_decay;
    target_state(5) *= z_decay;
    // v_yaw 保持不变（旋转惯性较强，短时间内可信）
  }

  // ── 主动切板：face_angle 超过 45° 时翻转 armor_pair ──
  // 计算当前跟踪面的装甲板朝向
  double yaw = target_state(6);
  int armors_n = static_cast<int>(tracked_armors_num);
  double armor_interval = 2.0 * M_PI / armors_n; // 板间角

  // 当前面板的法向量 yaw = target_yaw + current_pair * interval/2
  // (pair 0 对应 yaw 方向，pair 1 对应 yaw + PI/2)
  double current_plate_yaw = yaw + current_armor_pair_ * armor_interval / 2.0;

  // face_angle = 当前板朝向与相机方向的夹角
  double face_angle = std::abs(
      angles::shortest_angular_distance(current_plate_yaw, camera_yaw));

  // 板间角的一半 = 45°(4板) / 60°(3板) / 90°(2板)
  // 超过此角度时下位机会切到下一块板
  double switch_threshold = armor_interval / 2.0;

  if (face_angle > switch_threshold) {
    if (armors_n == 4) {
      current_armor_pair_ ^= 1;
    } else if (armors_n == 3) {
      double vyaw = target_state(7);
      if (vyaw > 0) {
        current_armor_pair_ = (current_armor_pair_ + 1) % 3;
      } else {
        current_armor_pair_ = (current_armor_pair_ + 2) % 3;
      }
    }
    RCLCPP_INFO(rclcpp::get_logger("armor_tracker"),
                "Predictive pair switch: face_angle=%.1f° > threshold=%.1f°, "
                "new pair=%d",
                face_angle * 180.0 / M_PI, switch_threshold * 180.0 / M_PI,
                current_armor_pair_);
  }

  filterSetState(target_state);
}

Eigen::MatrixXd Tracker::filterPredict() {
  return std::visit([](auto &f) { return f.predict(); }, filter_);
}

Eigen::MatrixXd Tracker::filterUpdate(const Eigen::VectorXd &z) {
  return std::visit([&z](auto &f) { return f.update(z); }, filter_);
}

void Tracker::filterSetState(const Eigen::VectorXd &x) {
  std::visit([&x](auto &f) { f.setState(x); }, filter_);
}

Eigen::VectorXd Tracker::filterGetState() const {
  return std::visit([](const auto &f) { return f.getState(); }, filter_);
}

void Tracker::filterResetPartialP(const std::vector<int> &indices,
                                  double value) {
  std::visit([&indices, value](auto &f) { f.resetPartialP(indices, value); },
             filter_);
}

Eigen::MatrixXd Tracker::filterUpdateFromState(const Eigen::VectorXd &z) {
  return std::visit([&z](auto &f) { return f.updateFromState(z); }, filter_);
}

double Tracker::filterGetLastNIS() const {
  return std::visit([](const auto &f) { return f.getLastNIS(); }, filter_);
}

} // namespace rm_auto_aim
