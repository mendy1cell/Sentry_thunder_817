// Copyright 2022 Chen Jun

#ifndef ARMOR_PROCESSOR__TRACKER_HPP_
#define ARMOR_PROCESSOR__TRACKER_HPP_

// Eigen
#include <Eigen/Eigen>

// ROS
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/vector3.hpp>

// STD
#include <deque>
#include <memory>
#include <string>
#include <unordered_map>
#include <variant>
#include <vector>

#include "armor_tracker/extended_kalman_filter.hpp"
#include "armor_tracker/unscented_kalman_filter.hpp"
#include "auto_aim_interfaces/msg/armors.hpp"
#include "auto_aim_interfaces/msg/target.hpp"

namespace rm_auto_aim {

enum class ArmorsNum { NORMAL_4 = 4, BALANCE_2 = 2, OUTPOST_3 = 3 };

class Tracker {
public:
  Tracker(double max_match_distance, double max_match_yaw_diff,
          double dz_lpf_alpha, double dz_max_step);

  using Armors = auto_aim_interfaces::msg::Armors;
  using Armor = auto_aim_interfaces::msg::Armor;

  void init(const Armors::SharedPtr &armors_msg);

  void update(const Armors::SharedPtr &armors_msg);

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

  double info_position_diff;
  double info_yaw_diff;

  Eigen::VectorXd measurement;

  // 12D state: xc(0) vxc(1) yc(2) vyc(3) za(4) vza(5) yaw(6) vyaw(7) r1(8)
  // r2(9) dz1(10) dz2(11)
  Eigen::VectorXd target_state;

  // 当前跟踪的装甲板面索引 (0 或 1)
  // pair 0 → 使用 r1, za;  pair 1 → 使用 r2, za + dz
  int current_armor_pair_{0};

  // 从 target_state 中获取当前面/另一面的 r 和 dz（供外部读取）
  double getCurrentR() const {
    return (current_armor_pair_ == 0) ? target_state(8) : target_state(9);
  }
  double getOtherR() const {
    return (current_armor_pair_ == 0) ? target_state(9) : target_state(8);
  }
  double getDz() const { return target_state(10); }
  double getDz2() const { return target_state(11); }

  // TEMP_LOST 期间的自适应预测：速度衰减 + 主动切板
  // camera_yaw: 相机朝向（用于判断 face_angle）
  void applyAdaptivePrediction(double dt, double camera_yaw);

  int lost_count_{0};

private:
  void initEKF(const Armor &a);

  void updateArmorsNum(const Armor &a);

  void handleArmorJump(const Armor &a);

  void tryLockRadiusWithDualArmors(const std::vector<Armor> &same_id_armors,
                                   bool matched);

  double orientationToYaw(const geometry_msgs::msg::Quaternion &q);

  double
  orientationToYawReadonly(const geometry_msgs::msg::Quaternion &q) const;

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
