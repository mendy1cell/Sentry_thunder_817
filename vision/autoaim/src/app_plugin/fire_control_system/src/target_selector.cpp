// TargetSelector 实现 —— 移植 rm_serial_driver.cpp 选靶/盲跟/发火决策。
// 行为对齐源（逐段）: /home/ben/VSG/reference/rm_vision_ws/src/rm_serial_driver/src/rm_serial_driver.cpp
//   匿名工具 :29-116 / updateRearArmors :557-733 / publishSelectedTarget :735-762 /
//   resetRearHandoff :1207-1216 / sendDataVision 字段填充 :514-531
// 转移条件与阈值语义零改动；仅做 ROS→纯 C++ 的机械剥离。

#include "fire_control/target_selector.hpp"

#include "common/math.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace fire_control
{
namespace
{

// rm_serial_driver.cpp:41-47（wrapAngle 已收敛到 common::wrapAngle，见 common/math.hpp）
double angleDistance(const double a, const double b)
{
    return std::abs(common::wrapAngle(a - b));
}

// rm_serial_driver.cpp:56-59（相机光学系航向角）
double rearArmorYawInCamera(const RearArmorObservation &armor)
{
    return std::atan2(-armor.cam_x, armor.cam_z);
}

// rm_serial_driver.cpp:61-64
double rearArmorRange(const RearArmorObservation &armor)
{
    return std::sqrt(armor.cam_x * armor.cam_x + armor.cam_y * armor.cam_y +
                     armor.cam_z * armor.cam_z);
}

// rm_serial_driver.cpp:66-80（距图像中心最近者）
const RearArmorObservation *selectClosestArmor(const std::vector<RearArmorObservation> &armors)
{
    if (armors.empty())
        return nullptr;

    const RearArmorObservation *best_armor = &armors.front();
    for (const auto &armor : armors)
    {
        if (armor.distance_to_image_center < best_armor->distance_to_image_center)
            best_armor = &armor;
    }
    return best_armor;
}

// rm_serial_driver.cpp:82-108（同号优先同型，其次最近）
const RearArmorObservation *findArmorByNumberPreferType(
    const std::vector<RearArmorObservation> &armors, const std::string &number,
    const std::string &type)
{
    const RearArmorObservation *same_type = nullptr;
    const RearArmorObservation *same_number = nullptr;

    for (const auto &armor : armors)
    {
        if (armor.number != number)
            continue;

        if (same_number == nullptr ||
            armor.distance_to_image_center < same_number->distance_to_image_center)
        {
            same_number = &armor;
        }

        if (armor.type == type &&
            (same_type == nullptr ||
             armor.distance_to_image_center < same_type->distance_to_image_center))
        {
            same_type = &armor;
        }
    }

    return same_type != nullptr ? same_type : same_number;
}

} // namespace

TargetSelector::TargetSelector(const SelectorParams &params) : params_(params) {}

// ---- 纯映射工具 --------------------------------------------------------------

SelectedTarget TargetSelector::fromFrontTrack(const TrackResult &track)
{
    // 12 维映射（tracker_node.cpp:433-446 权威口径）：
    // position.x/y/z = state(0/2/4)，velocity.x/y/z = state(1/3/5)，
    // yaw/v_yaw = state(6/7)，radius_1 = state(8)。
    // 原 tracker 在非跟踪帧发布零值目标，这里同样返回全零。
    SelectedTarget target;
    target.tracking = track.tracking && !track.aims.empty();
    if (!target.tracking)
        return target;

    target.id = track.target_id;
    target.armors_num = track.armors_num;

    const Aim &aim = track.aims.front();
    target.x = aim.armor_state[0];
    target.vx = aim.armor_state[1];
    target.y = aim.armor_state[2];
    target.vy = aim.armor_state[3];
    target.z = aim.armor_state[4];
    target.vz = aim.armor_state[5];
    target.yaw = aim.armor_state[6];
    target.v_yaw = aim.armor_state[7];
    target.radius_1 = aim.armor_state[8];
    target.radius_2 = aim.another_R;
    target.dz = aim.delta_y;
    target.dz2 = aim.another_dz;
    return target;
}

std::uint8_t TargetSelector::encodeTargetId(const std::string &id)
{
    // ID_UNIT8_MAP.at() 语义（rm_serial_driver.cpp:510-512）；映射表单一事实来源
    // 为 FireResult.hpp 的 kTargetIdMap。
    for (const auto &[name, code] : kTargetIdMap)
    {
        if (name == id)
            return code;
    }
    throw std::out_of_range("[TargetSelector] unknown target id: '" + id + "'");
}

std::uint8_t TargetSelector::guessArmorCount(const std::string &number, const std::string &type)
{
    (void)type; // 原实现即不使用 type（rm_serial_driver.cpp:49-54）
    if (number == "outpost")
        return 3;
    return 4;
}

// ---- 事件输入 ----------------------------------------------------------------

void TargetSelector::updateGimbalState(const GimbalState &state)
{
    const bool first = !has_gimbal_state_;
    has_gimbal_state_ = true; // 对齐原语义：置位后永不回落
    gimbal_ = state;
    if (first)
        pushEvent("gimbal_state acquired: big_yaw_abs=" + std::to_string(gimbal_.big_yaw_abs) +
                  " small_yaw_ready=" + (gimbal_.small_yaw_ready ? "1" : "0"));
}

FireResult TargetSelector::updateFrontTarget(const TrackResult &track, double now_sec,
                                             AimMode mode)
{
    // rm_serial_driver.cpp:550-555
    latest_front_target_ = fromFrontTrack(track);
    latest_front_target_time_ = now_sec;
    return select(now_sec, mode);
}

FireResult TargetSelector::updateRearArmors(const std::vector<RearArmorObservation> &armors,
                                            double now_sec, AimMode mode)
{
    // rm_serial_driver.cpp:557-733 逐分支移植。
    SelectedTarget target; // tracking=false 起步（:559-564）
    const RearArmorObservation *closest_armor = selectClosestArmor(armors);

    // GimbalState 硬门控（:566-574）
    if (!has_gimbal_state_)
    {
        resetRearHandoff("gimbal_state_not_ready");
        latest_rear_target_ = target;
        latest_rear_target_time_ = now_sec;
        return select(now_sec, mode);
    }

    // 空装甲帧（:576-604）：HANDOFF 下先尝试盲跟（未完成且未超时），否则复位
    if (armors.empty())
    {
        if (rear_handoff_state_ == RearHandoffState::HANDOFF)
        {
            const bool handoff_done =
                angleDistance(gimbal_.big_yaw_abs, rear_handoff_yaw_) <=
                params_.rear_handoff_done_th;
            const bool handoff_timeout =
                (now_sec - rear_handoff_start_time_) >= params_.rear_handoff_timeout_sec;

            if (!handoff_done && !handoff_timeout)
            {
                // 盲跟：沿用上一帧目标，仅覆写 tracking/id/yaw（:584-594）
                target = latest_rear_target_;
                target.tracking = true;
                target.id = rear_locked_id_;
                target.yaw = rear_handoff_yaw_;
                latest_rear_target_ = target;
                latest_rear_target_time_ = now_sec;
                return select(now_sec, mode);
            }
        }

        resetRearHandoff("detector_armors_empty");
        latest_rear_target_ = target;
        latest_rear_target_time_ = now_sec;
        return select(now_sec, mode);
    }

    // 非空但无最近装甲（:606-613；防御分支，保持原结构）
    if (closest_armor == nullptr)
    {
        resetRearHandoff("closest_armor_null");
        latest_rear_target_ = target;
        latest_rear_target_time_ = now_sec;
        return select(now_sec, mode);
    }

    // IDLE → ACQUIRING（:615-627）
    if (rear_handoff_state_ == RearHandoffState::IDLE)
    {
        rear_handoff_state_ = RearHandoffState::ACQUIRING;
        rear_candidate_id_ = closest_armor->number;
        rear_candidate_type_ = closest_armor->type;
        rear_candidate_rel_yaw_ = rearArmorYawInCamera(*closest_armor);
        rear_candidate_confirm_count_ = 1;
        pushEvent("IDLE->ACQUIRING: candidate=" + rear_candidate_id_ + "/" +
                  rear_candidate_type_ + " rel_yaw=" + std::to_string(rear_candidate_rel_yaw_));

        latest_rear_target_ = target;
        latest_rear_target_time_ = now_sec;
        return select(now_sec, mode);
    }

    // ACQUIRING 确认（:629-675）
    if (rear_handoff_state_ == RearHandoffState::ACQUIRING)
    {
        const RearArmorObservation *candidate_armor = findArmorByNumberPreferType(
            armors, rear_candidate_id_, rear_candidate_type_);

        if (candidate_armor == nullptr)
        {
            // 候选丢失：退回最近装甲重新计数（:633-644）
            rear_candidate_id_ = closest_armor->number;
            rear_candidate_type_ = closest_armor->type;
            rear_candidate_rel_yaw_ = rearArmorYawInCamera(*closest_armor);
            rear_candidate_confirm_count_ = 1;
            pushEvent("candidate_lost_reset_to_closest: id=" + rear_candidate_id_);

            latest_rear_target_ = target;
            latest_rear_target_time_ = now_sec;
            return select(now_sec, mode);
        }

        const double candidate_rel_yaw = rearArmorYawInCamera(*candidate_armor);
        if (angleDistance(candidate_rel_yaw, rear_candidate_rel_yaw_) <=
            params_.rear_lock_rel_yaw_th)
        {
            rear_candidate_confirm_count_++;
        }
        else
        {
            rear_candidate_confirm_count_ = 1;
        }

        rear_candidate_id_ = candidate_armor->number;
        rear_candidate_type_ = candidate_armor->type;
        rear_candidate_rel_yaw_ = candidate_rel_yaw;

        if (rear_candidate_confirm_count_ < params_.rear_lock_confirm_frames)
        {
            latest_rear_target_ = target;
            latest_rear_target_time_ = now_sec;
            return select(now_sec, mode);
        }

        // 确认帧数达标 → HANDOFF 锁定（:668-674）
        rear_handoff_state_ = RearHandoffState::HANDOFF;
        rear_locked_id_ = rear_candidate_id_;
        rear_locked_type_ = rear_candidate_type_;
        rear_handoff_yaw_ =
            common::wrapAngle(gimbal_.big_yaw_abs + params_.rear_camera_yaw_offset + candidate_rel_yaw);
        rear_handoff_start_time_ = now_sec;
        pushEvent("ACQUIRING->HANDOFF: locked=" + rear_locked_id_ + "/" + rear_locked_type_ +
                  " handoff_yaw=" + std::to_string(rear_handoff_yaw_) + " confirm=" +
                  std::to_string(rear_candidate_confirm_count_));
        // 原 Fall Through：锁定当帧继续走锁定装甲跟踪（:675 → :677）
    }

    // HANDOFF：锁定装甲跟踪 / 盲跟 / 复位（:677-713）
    const RearArmorObservation *locked_armor = findArmorByNumberPreferType(
        armors, rear_locked_id_, rear_locked_type_);
    if (locked_armor != nullptr)
    {
        rear_locked_type_ = locked_armor->type;
        const double range = rearArmorRange(*locked_armor);
        target.x = range * std::cos(rear_handoff_yaw_);
        target.y = range * std::sin(rear_handoff_yaw_);
    }
    else
    {
        const bool handoff_done =
            angleDistance(gimbal_.big_yaw_abs, rear_handoff_yaw_) <=
            params_.rear_handoff_done_th;
        const bool handoff_timeout =
            (now_sec - rear_handoff_start_time_) >= params_.rear_handoff_timeout_sec;

        if (!handoff_done && !handoff_timeout)
        {
            // 锁定装甲暂时丢失：盲跟（:693-704）
            target = latest_rear_target_;
            target.tracking = true;
            target.id = rear_locked_id_;
            target.yaw = rear_handoff_yaw_;
            latest_rear_target_ = target;
            latest_rear_target_time_ = now_sec;
            return select(now_sec, mode);
        }

        resetRearHandoff("locked_armor_missing_reset");
        latest_rear_target_ = target;
        latest_rear_target_time_ = now_sec;
        return select(now_sec, mode);
    }

    // 后端 Target 合成（:715-727）：零速度、默认半径 0.26、z=0
    target.tracking = true;
    target.id = rear_locked_id_;
    target.armors_num = guessArmorCount(rear_locked_id_, rear_locked_type_);
    target.z = 0.0;
    target.vx = 0.0;
    target.vy = 0.0;
    target.vz = 0.0;
    target.yaw = rear_handoff_yaw_;
    target.v_yaw = 0.0;
    target.radius_1 = params_.rear_target_default_radius;
    target.radius_2 = params_.rear_target_default_radius;
    target.dz = 0.0;
    target.dz2 = 0.0;

    latest_rear_target_ = target;
    latest_rear_target_time_ = now_sec;
    return select(now_sec, mode);
}

// ---- 选择与发火（publishSelectedTarget 移植，:735-762） ------------------------

FireResult TargetSelector::select(double now_sec, AimMode mode)
{
    const bool front_fresh = latest_front_target_.tracking &&
                             (now_sec - latest_front_target_time_) < params_.front_fresh_timeout;
    const bool rear_fresh = latest_rear_target_.tracking &&
                            (now_sec - latest_rear_target_time_) < params_.front_fresh_timeout;

    SelectedTarget selected;
    FireResult result;
    result.mode = mode;

    if (front_fresh)
    {
        selected = latest_front_target_;
        latest_rear_target_allow_fire_ = true;   // :747
        resetRearHandoff("front_selected");      // :748
        result.selection = FireResult::SelectionSource::Front;
    }
    else if (rear_fresh)
    {
        selected = latest_rear_target_;
        latest_rear_target_allow_fire_ = false;  // :751
        result.selection = FireResult::SelectionSource::Rear;
    }
    else
    {
        latest_rear_target_allow_fire_ = false;  // :756
        result.selection = FireResult::SelectionSource::None;
    }
    last_selection_source_ = result.selection;
    last_selection_tracking_ = selected.tracking;

    // sendDataVision 字段填充（:514-531）：tracking/allow_fire(锁存)/id/armors_num/12 维
    result.target.tracking = selected.tracking;
    result.target.allow_fire = latest_rear_target_allow_fire_; // :517 锁存读出
    result.target.id = encodeTargetId(selected.id);
    result.target.armors_num = static_cast<std::uint8_t>(selected.armors_num);
    result.target.state = {static_cast<float>(selected.x), static_cast<float>(selected.y),
                           static_cast<float>(selected.z), static_cast<float>(selected.yaw),
                           static_cast<float>(selected.vx), static_cast<float>(selected.vy),
                           static_cast<float>(selected.vz), static_cast<float>(selected.v_yaw),
                           static_cast<float>(selected.radius_1),
                           static_cast<float>(selected.radius_2),
                           static_cast<float>(selected.dz), static_cast<float>(selected.dz2)};

    // 框架级命令位（0xA5 之外的 FireResult 既有字段）：is_ready 恒 true 语义下
    // 发火门控即 allow_fire 锁存；rune 分支 T11 再补。
    result.is_find_target = selected.tracking;
    result.is_enable_fire = latest_rear_target_allow_fire_;
    result.is_find_buff = false;
    return result;
}

void TargetSelector::resetRearHandoff(const char *reason)
{
    // rm_serial_driver.cpp:1207-1216 全字段复位；仅在实际离开非 IDLE 态时记录事件
    const bool was_active = rear_handoff_state_ != RearHandoffState::IDLE;
    rear_handoff_state_ = RearHandoffState::IDLE;
    rear_candidate_id_.clear();
    rear_candidate_type_.clear();
    rear_candidate_rel_yaw_ = 0.0;
    rear_candidate_confirm_count_ = 0;
    rear_locked_id_.clear();
    rear_locked_type_.clear();
    rear_handoff_yaw_ = 0.0;

    if (was_active)
        pushEvent(std::string("HANDOFF/ACQUIRING reset: reason=") + reason);
}

const char *TargetSelector::rearHandoffStateName(RearHandoffState state)
{
    // rm_serial_driver.cpp:829-840
    switch (state)
    {
        case RearHandoffState::IDLE:
            return "IDLE";
        case RearHandoffState::ACQUIRING:
            return "ACQUIRING";
        case RearHandoffState::HANDOFF:
            return "HANDOFF";
        default:
            return "UNKNOWN";
    }
}

std::vector<std::string> TargetSelector::drainEvents()
{
    std::vector<std::string> events;
    events.swap(events_);
    return events;
}

void TargetSelector::pushEvent(const std::string &event)
{
    // 连续相同事件去重（如每帧 gimbal_state_not_ready 复位），遥测不刷屏
    if (event == last_event_)
        return;
    last_event_ = event;
    events_.push_back(event);
}

} // namespace fire_control
