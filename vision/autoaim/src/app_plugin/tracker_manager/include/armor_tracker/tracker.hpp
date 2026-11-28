// Copyright 2022 Chen Jun
//
// ROS-free port of rm_vision_ws armor_tracker 12D target tracker.
// Source (behavior parity, ZERO math change):
//   /home/ben/VSG/reference/rm_vision_ws/src/rm_auto_aim/armor_tracker/
//     include/armor_tracker/tracker.hpp
//     src/tracker.cpp
//
// Substitutions (mechanics only):
//   - auto_aim_interfaces::msg::{Armor,Armors} -> armor_tracker/types.hpp PODs
//   - geometry_msgs::msg::Quaternion + tf2::quatRotate -> Eigen::Quaterniond
//     (armor normal = R * (1,0,0), identical to tf2::quatRotate(q, (1,0,0)))
//   - angles::shortest_angular_distance -> normalize/shortest helpers above
//   - RCLCPP_* -> glog LOG(*) with "[TrackerManager]" prefix
// The state machine transfer conditions, the filter math, the ArmorJump dz LPF
// (alpha=0.2 config, max step 0.012 config), the radius locking, the NIS
// chi-square watchdog and the TEMP_LOST adaptive prediction are UNTOUCHED.

#ifndef ARMOR_PROCESSOR__TRACKER_HPP_
#define ARMOR_PROCESSOR__TRACKER_HPP_

// Eigen
#include <Eigen/Eigen>

// STD
#include <cfloat>
#include <deque>
#include <memory>
#include <string>
#include <unordered_map>
#include <variant>
#include <vector>

#include <glog/logging.h>

#include "armor_tracker/extended_kalman_filter.hpp"
#include "armor_tracker/types.hpp"
#include "armor_tracker/unscented_kalman_filter.hpp"

namespace rm_auto_aim {

enum class ArmorsNum { NORMAL_4 = 4, BALANCE_2 = 2, OUTPOST_3 = 3 };

class Tracker {
public:
  Tracker(double max_match_distance, double max_match_yaw_diff,
          double dz_lpf_alpha, double dz_max_step);

  using Armors = rm_auto_aim::Armors;
  using Armor = rm_auto_aim::Armor;

  void init(const Armors &armors_msg);

  // 手动选靶：以指定装甲板重新初始化（任意状态切入 DETECTING，并清空
  // 检测/丢失计数与 NIS 窗口）。
  void initSelected(const Armor &armor);

  void update(const Armors &armors_msg);

  using FilterVariant =
      std::variant<ExtendedKalmanFilter, UnscentedKalmanFilter>;
  FilterVariant filter_;

  Eigen::MatrixXd filterPredict();
  Eigen::MatrixXd filterUpdate(const Eigen::VectorXd &z);
  void filterSetState(const Eigen::VectorXd &x);
  Eigen::VectorXd filterGetState() const;
  void filterResetPartialP(const std::vector<int> &indices, double value);
  Eigen::MatrixXd filterUpdateFromState(const Eigen::VectorXd &z);
  double filterGetLastNIS() const;

  int tracking_thres;
  int lost_thres;

  enum State {
    LOST,
    DETECTING,
    TRACKING,
    TEMP_LOST,
  } tracker_state;

  std::string tracked_id;
  Armor tracked_armor;
  ArmorsNum tracked_armors_num;

  Eigen::VectorXd measurement;

  // 12D state: xc(0) vxc(1) yc(2) vyc(3) za(4) vza(5) yaw(6) vyaw(7) r1(8)
  // r2(9) dz1(10) dz2(11)
  Eigen::VectorXd target_state;

  // 当前跟踪的装甲板面索引 (0 或 1)
  // pair 0 → 使用 r1, za;  pair 1 → 使用 r2, za + dz
  int current_armor_pair_{0};

  // 从 target_state 中获取当前面的 r（handleArmorJump 重置状态时内部使用）
  double getCurrentR() const {
    return (current_armor_pair_ == 0) ? target_state(8) : target_state(9);
  }

  // TEMP_LOST 期间的自适应预测：速度衰减（不再切板，见 tracker.cpp）
  void applyAdaptivePrediction();

  int lost_count_{0};

private:
  void initFromArmor(const Armor &a);

  void initEKF(const Armor &a);

  void updateArmorsNum(const Armor &a);

  void handleArmorJump(const Armor &a);

  void tryLockRadiusWithDualArmors(const std::vector<Armor> &same_id_armors,
                                   bool matched);

  double orientationToYaw(const Eigen::Quaterniond &q);

  double orientationToYawReadonly(const Eigen::Quaterniond &q) const;

  Eigen::Vector3d getArmorPositionFromState(const Eigen::VectorXd &x);

  // Number voting
  std::deque<std::string> number_vote_buffer_;
  static constexpr int kNumberVoteWindow = 3;
  std::string getVotedNumber() const;

  double max_match_distance_;
  double max_match_yaw_diff_;
  // ArmorJump dz update smoothing to suppress z-axis jitter on fast spinning.
  double dz_lpf_alpha_;
  double dz_max_step_;

  int detect_count_;

  double last_yaw_;

  // Dual-armor geometric radius locking for 4-armor targets.
  bool r_locked_{false};
  int r_sample_count_{0};
  double r_current_sum_{0.0};
  double r_other_sum_{0.0};
  double locked_r_current_{0.26};
  double locked_r_other_{0.26};
  static constexpr int kRadiusLockSamples = 5;

  // NIS (Normalized Innovation Squared) divergence detection
  std::deque<bool> nis_window_;

public:
  size_t nis_window_size_{50};
  double nis_threshold_{9.49};  // chi-square df=4, p=0.05
  double nis_failure_rate_threshold_{0.4};
  int nis_cooldown_after_jump_{5};

  int nis_cooldown_counter_{0};
};

} // namespace rm_auto_aim

#endif // ARMOR_PROCESSOR__TRACKER_HPP_
