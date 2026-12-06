// tracker_node_core — see header for the contract and source map.
//
// Source (behavior parity, ZERO math change):
//   rm_vision_ws/src/rm_auto_aim/armor_tracker/src/tracker_node.cpp
//   (constructor filter lambdas + armorsCallback + /tracker/reset service)

#include "tracker_manager/tracker_node_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "armor_tracker/unscented_kalman_filter.hpp"

namespace tracker_manager
{

using rm_auto_aim::ArmorsNum;
using rm_auto_aim::shortest_angular_distance;
using Tracker = rm_auto_aim::Tracker;

TrackerNodeCore::TrackerNodeCore(const TrackerNodeParams & params) : p_(params)
{
    // Tracker (Tracker ctor args + node-level tuning fields)
    tracker_ = std::make_unique<Tracker>(p_.max_match_distance, p_.max_match_yaw_diff,
                                         p_.dz_lpf_alpha, p_.dz_max_step);
    tracker_->tracking_thres = p_.tracking_thres;
    tracker_->nis_window_size_ = static_cast<size_t>(p_.nis_window_size);
    tracker_->nis_threshold_ = p_.nis_threshold;
    tracker_->nis_failure_rate_threshold_ = p_.nis_failure_rate_threshold;
    tracker_->nis_cooldown_after_jump_ = p_.nis_cooldown_after_jump;

    // EKF
    // xa = x_armor, xc = x_robot_center
    // 12D state: xc(0) vxc(1) yc(2) vyc(3) za(4) vza(5) yaw(6) vyaw(7) r1(8)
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
    // J_f - Jacobian of process function (12x12)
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
    // h - Observation function (12 -> 4)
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
    // J_h - Jacobian of observation function (4x12)
    auto j_h = [this](const Eigen::VectorXd &x) {
      Eigen::MatrixXd h(4, 12);
      double yaw = x(6);
      int pair = tracker_->current_armor_pair_;
      double r = (pair == 0) ? x(8) : x(9);
      h.setZero();
      // clang-format off
      //       xc   v_xc yc   v_yc za   v_za yaw          v_yaw r1          r2          dz          dz2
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
    // update_Q - process noise covariance matrix (12x12)
    auto u_q = [this]() {
      Eigen::MatrixXd q(12, 12);
      q.setZero();
      double t = dt_, x = p_.s2qxyz, y = p_.s2qyaw, r = p_.s2qr;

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

      double q_x_x = std::pow(t, 4) / 4 * x, q_x_vx = std::pow(t, 3) / 2 * x,
             q_vx_vx = std::pow(t, 2) * x;
      double q_y_y = std::pow(t, 4) / 4 * y, q_y_vy = std::pow(t, 3) / 2 * y,
             q_vy_vy = std::pow(t, 2) * y;
      double q_r = std::pow(t, 4) / 4 * r;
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
    auto u_r = [this](const Eigen::VectorXd &z) {
      Eigen::DiagonalMatrix<double, 4> r;
      double x = p_.r_xyz_factor;

      // 测量量 z = [xa, ya, za, yaw]（直角坐标）
      double center_yaw = std::atan2(z[1], z[0]);  // 视线方向
      double delta_angle =
        std::abs(shortest_angular_distance(center_yaw, z[3]));

      double xy_scale = 1.0 + p_.r_xy_delta_scale * std::log(delta_angle + 1.0);
      double z_scale = 1.0 + p_.r_z_delta_scale * std::log(delta_angle + 1.0);
      double yaw_scale = 1.0 + p_.r_yaw_delta_scale * std::log(delta_angle + 1.0);

      r.diagonal() << std::abs(x * z[0]) * xy_scale, std::abs(x * z[1]) * xy_scale,
          std::abs(x * z[2]) * z_scale, p_.r_yaw * yaw_scale;
      return r;
    };
    // P - error estimate covariance matrix (12x12)
    Eigen::DiagonalMatrix<double, 12> p0;
    p0.setIdentity();
    if (p_.filter_type == "ukf") {
      tracker_->filter_ = rm_auto_aim::UnscentedKalmanFilter{
          f, h, u_q, u_r, Eigen::MatrixXd(p0), p_.ukf_alpha, p_.ukf_beta, p_.ukf_kappa};
    } else {
      tracker_->filter_ = rm_auto_aim::ExtendedKalmanFilter{
          f, h, j_f, j_h, u_q, u_r, Eigen::MatrixXd(p0)};
    }
}

void TrackerNodeCore::reset()
{
    // /tracker/reset service parity: the state flips to LOST. The manual
    // select lock / pending command belong to the old session and are dropped.
    tracker_->tracker_state = Tracker::LOST;
    temp_lost_elapsed_ = 0.0;
    locked_id_.clear();
    lock_lost_since_.reset();
    pending_cmd_ = SelectCommand::None;
    pending_since_.reset();
    LOG(INFO) << "[TrackerManager] Tracker reset!";
}

void TrackerNodeCore::apply_control(const ControlSignal & signal)
{
    if (signal.reset_tracker)
        reset();

    // Manual select bits are levels held by the MCU for >= 50 ms per key press;
    // act on rising edges only so a held bit cannot re-trigger every frame.
    if (p_.target_select_enable)
    {
        if (signal.select_relock && !prev_relock_)
            request_select(SelectCommand::Relock);
        if (signal.select_left && !prev_left_)
            request_select(SelectCommand::Left);
        if (signal.select_right && !prev_right_)
            request_select(SelectCommand::Right);
    }
    prev_relock_ = signal.select_relock;
    prev_left_ = signal.select_left;
    prev_right_ = signal.select_right;
}

void TrackerNodeCore::request_select(SelectCommand cmd)
{
    if (!p_.target_select_enable || cmd == SelectCommand::None)
        return;
    pending_cmd_ = cmd;  // a newer key press replaces an unserved older one
    pending_since_.reset();
}

namespace
{
const char * selectName(SelectCommand cmd)
{
    switch (cmd)
    {
        case SelectCommand::Relock: return "relock";
        case SelectCommand::Left: return "left";
        case SelectCommand::Right: return "right";
        default: return "none";
    }
}
}  // namespace

bool TrackerNodeCore::apply_pending_select(const Armors & armors, const timetool::Timestamp & time,
                                           std::optional<double> view_azimuth)
{
    if (pending_cmd_ == SelectCommand::None)
        return false;
    if (!pending_since_)
        pending_since_ = time;
    else if (timetool::minus<std::chrono::seconds>(time, *pending_since_) >
             p_.target_select_pending_timeout)
    {
        LOG(INFO) << "[TrackerManager] select " << selectName(pending_cmd_)
                  << " dropped: no candidate within "
                  << p_.target_select_pending_timeout << "s";
        pending_cmd_ = SelectCommand::None;
        pending_since_.reset();
        return false;
    }
    if (armors.armors.empty())
        return false;

    int idx = -1;
    if (pending_cmd_ == SelectCommand::Relock)
    {
        double min_distance = DBL_MAX;
        for (std::size_t i = 0; i < armors.armors.size(); ++i)
        {
            if (armors.armors[i].distance_to_image_center < min_distance)
            {
                min_distance = armors.armors[i].distance_to_image_center;
                idx = static_cast<int>(i);
            }
        }
    }
    else
    {
        const bool left = pending_cmd_ == SelectCommand::Left;
        if (tracker_->tracker_state != Tracker::LOST)
        {
            // Reference = current target center; another vehicle only.
            const auto & x = tracker_->target_state;
            idx = pickSideArmor(armors, std::atan2(x(2), x(0)), left, tracker_->tracked_id);
        }
        else if (view_azimuth)
        {
            idx = pickSideArmor(armors, *view_azimuth, left, "");
        }
        else
        {
            // No target and no gimbal yaw: use the armor nearest the image
            // center as the reference and pick a different vehicle beside it.
            const rm_auto_aim::Armor * center = &armors.armors.front();
            for (const auto & a : armors.armors)
                if (a.distance_to_image_center < center->distance_to_image_center)
                    center = &a;
            idx = pickSideArmor(armors, std::atan2(center->position.y(), center->position.x()),
                                left, center->number);
        }
    }
    if (idx < 0)
        return false;  // keep pending until timeout; current tracking untouched

    const auto & chosen = armors.armors[static_cast<std::size_t>(idx)];
    tracker_->initSelected(chosen);
    locked_id_ = chosen.number;
    lock_lost_since_.reset();
    LOG(INFO) << "[TrackerManager] select " << selectName(pending_cmd_)
              << " -> id=" << chosen.number << " (locked)";
    pending_cmd_ = SelectCommand::None;
    pending_since_.reset();
    return true;
}

void TrackerNodeCore::update_id_lock(const timetool::Timestamp & time)
{
    if (locked_id_.empty())
        return;
    if (!lock_lost_since_)
    {
        lock_lost_since_ = time;
        return;
    }
    if (timetool::minus<std::chrono::seconds>(time, *lock_lost_since_) >
        p_.target_select_lock_timeout)
    {
        LOG(INFO) << "[TrackerManager] select lock id=" << locked_id_ << " released after "
                  << p_.target_select_lock_timeout << "s lost";
        locked_id_.clear();
        lock_lost_since_.reset();
    }
}

Eigen::VectorXd toCurrentArmorBasis(const Eigen::VectorXd & state,
                                    rm_auto_aim::ArmorsNum armors_num, int armor_pair)
{
    Eigen::VectorXd s = state;
    if (state.size() != 12)
        return s;
    if (armors_num == ArmorsNum::NORMAL_4 && armor_pair == 1)
    {
        s(8) = state(9);
        s(9) = state(8);
        s(4) = state(4) + state(10);
        s(10) = -state(10);
    }
    else if (armors_num == ArmorsNum::OUTPOST_3 && (armor_pair == 1 || armor_pair == 2))
    {
        // armor at yaw + i*2pi/3 belongs to pair (k+i)%3 (handleArmorJump:
        // yaw_diff>0 -> pair+1).
        const double off[3] = {0.0, state(10), state(11)};
        const int k = armor_pair;
        s(4) = state(4) + off[k];
        s(10) = off[(k + 1) % 3] - off[k];
        s(11) = off[(k + 2) % 3] - off[k];
    }
    return s;
}

int pickSideArmor(const rm_auto_aim::Armors & armors, double ref_azimuth, bool left,
                  const std::string & exclude_id)
{
    constexpr double kMinSeparation = 1e-3;  // rad
    int best = -1;
    double best_abs = DBL_MAX;
    for (std::size_t i = 0; i < armors.armors.size(); ++i)
    {
        const auto & a = armors.armors[i];
        if (!exclude_id.empty() && a.number == exclude_id)
            continue;
        // positive = counter-clockwise = left (odom z-up)
        const double d = shortest_angular_distance(
            ref_azimuth, std::atan2(a.position.y(), a.position.x()));
        if (left ? d <= kMinSeparation : d >= -kMinSeparation)
            continue;
        if (std::abs(d) < best_abs)
        {
            best_abs = std::abs(d);
            best = static_cast<int>(i);
        }
    }
    return best;
}

TargetSnapshot TrackerNodeCore::process(const Armors & armors_msg,
                                        std::optional<double> view_azimuth)
{
    // Tranform armor position from image frame to world coordinate
    // (done upstream: PnP + odom->camera chain from the ecs_data snapshot).
    Armors armors = armors_msg;

    // Filter abnormal armors
    armors.armors.erase(
        std::remove_if(armors.armors.begin(), armors.armors.end(),
                       [this](const rm_auto_aim::Armor &armor) {
                         if (abs(armor.position.z()) > 1.2 ||
                             Eigen::Vector2d(armor.position.x(),
                                             armor.position.y())
                                     .norm() > p_.max_armor_distance) {
                           return true;
                         }
                         // Reject horizontal plates (e.g. outpost top plate):
                         // compute armor normal pitch from quaternion
                         Eigen::Vector3d normal =
                             armor.orientation * Eigen::Vector3d(1, 0, 0);
                         double pitch = std::asin(-normal.z());
                         if (std::abs(pitch) > p_.max_armor_pitch) {
                           return true;
                         }
                         return false;
                       }),
        armors.armors.end());

    // Init message / target fill
    TargetSnapshot snapshot;
    const timetool::Timestamp time = armors.timestamp;

    // Manual target select (0x5A bit3-5): re-init on the chosen armor; this
    // frame then ends like an init frame (not tracking yet).
    if (p_.target_select_enable && apply_pending_select(armors, time, view_azimuth)) {
      temp_lost_elapsed_ = 0.0;
      last_time_ = time;
      is_first_frame_ = false;
      return snapshot;
    }

    // Update tracker
    if (tracker_->tracker_state == Tracker::LOST) {
      temp_lost_elapsed_ = 0.0;
      if (!locked_id_.empty()) {
        // Manually selected target lost: re-acquire the same id only, until
        // the lock times out.
        update_id_lock(time);
      }
      if (!locked_id_.empty()) {
        Armors same_id;
        same_id.timestamp = armors.timestamp;
        for (const auto &armor : armors.armors)
          if (armor.number == locked_id_)
            same_id.armors.push_back(armor);
        tracker_->init(same_id);
      } else {
        tracker_->init(armors);
      }
      snapshot.tracking = false;
    } else {
      lock_lost_since_.reset();
      dt_ = timetool::minus<std::chrono::seconds>(time, last_time_);
      // Snapshot-timestamp hardening (see header): duplicate / out-of-order
      // frame stamps must not reach the int(x/dt) casts below as inf/UB.
      if (!(dt_ > 0.0))
        dt_ = 1e-6;

      // Large dt protection: reset tracker if inter-frame gap is abnormally large
      if (!is_first_frame_ && dt_ > p_.max_dt) {
        LOG(WARNING) << "[TrackerManager] Large dt detected: " << dt_
                     << "s (max: " << p_.max_dt << "s), resetting tracker";
        tracker_->tracker_state = Tracker::LOST;
        temp_lost_elapsed_ = 0.0;
        last_time_ = time;
        is_first_frame_ = false;
        return snapshot;
      }

      // Per-target-type lost threshold: outpost has larger blind zones (120° intervals).
      // Gate TEMP_LOST -> LOST by accumulated elapsed time instead of lost_count_ * dt_
      // so instantaneous frame-time jitter cannot prematurely drop the track.
      double effective_lost_time = p_.lost_time_thres;
      if (tracker_->tracked_armors_num == ArmorsNum::OUTPOST_3) {
        effective_lost_time = p_.lost_time_thres_outpost;
      } else if (tracker_->tracked_armors_num == ArmorsNum::BALANCE_2) {
        effective_lost_time = p_.lost_time_thres_balance;
      }
      const bool was_temp_lost = (tracker_->tracker_state == Tracker::TEMP_LOST);
      const bool would_exceed_lost =
          was_temp_lost && (temp_lost_elapsed_ + dt_ > effective_lost_time + 1e-9);
      tracker_->lost_thres = would_exceed_lost ? 0 : std::numeric_limits<int>::max();
      tracker_->update(armors);

      if (tracker_->tracker_state == Tracker::TEMP_LOST) {
        temp_lost_elapsed_ += dt_;
      } else {
        temp_lost_elapsed_ = 0.0;
      }

      if (tracker_->tracker_state == Tracker::DETECTING) {
        snapshot.tracking = false;
      } else if (tracker_->tracker_state == Tracker::TRACKING ||
                 tracker_->tracker_state == Tracker::TEMP_LOST) {
        // TEMP_LOST: 继续输出预测状态，直到累计预测时长超限（单调递增，不随单帧 dt 抖动）
        if (tracker_->tracker_state == Tracker::TEMP_LOST) {
          if (temp_lost_elapsed_ > p_.max_prediction_duration + 1e-9) {
            snapshot.tracking = false;
          } else {
            // 自适应预测：速度衰减
            tracker_->applyAdaptivePrediction();
            snapshot.tracking = true;
          }
        } else {
          snapshot.tracking = true;
        }

        if (snapshot.tracking) {
          // Fill target message (auto_aim_interfaces::msg::Target parity)
          const auto &state = tracker_->target_state;
          snapshot.id = tracker_->tracked_id;
          snapshot.armors_num = static_cast<int>(tracker_->tracked_armors_num);
          // position.x/y/z + velocity.x/y/z + yaw + v_yaw + r1 + r2 + dz + dz2
          // (exact index mapping is asserted by tests/tracker_mapping_test.cpp),
          // re-based on the currently tracked armor (r1/z = this armor) so the
          // MCU armor expansion gets the right radius and height per plate.
          snapshot.state = toCurrentArmorBasis(state, tracker_->tracked_armors_num,
                                               tracker_->current_armor_pair_);
        }
      }
    }

    last_time_ = time;
    is_first_frame_ = false;

    return snapshot;
}

}  // namespace tracker_manager
