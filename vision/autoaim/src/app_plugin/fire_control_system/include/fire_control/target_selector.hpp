#pragma once

// TargetSelector —— 前后目标选择与发火决策（纯函数，无 Context 依赖，可单测）。
//
// 移植源（逐行对齐）: /home/ben/VSG/reference/rm_vision_ws/src/rm_serial_driver/src/rm_serial_driver.cpp
//   updateFrontTarget   (:550-555)      前端 Target 到达 → 存最新 + 重选
//   updateRearArmors    (:557-733)      后端盲跟状态机 IDLE→ACQUIRING→HANDOFF
//                                       （GimbalState 门控 :566-574、空帧盲跟 :576-604、
//                                        ACQUIRING 确认 :629-675、锁定跟踪/盲跟 :677-713、
//                                        Target 合成 :715-727 guessArmorCount/半径 0.26/零速度）
//   publishSelectedTarget(:735-762)     前端新鲜度优先（tracking && age<0.25s），否则后端，
//                                       否则 tracking=false；allow_fire 锁存
//                                       latest_rear_target_allow_fire_（:747-756, :517）
//   resetRearHandoff    (:1207-1216)    状态机复位
//
// 12 维状态消费口径（tracker_node.cpp:433-446 权威映射）：
//   TrackResult.Aim.armor_state[0..8] = xc,vxc,yc,vyc,za,vza,yaw,v_yaw,r1
//   another_R=r2、delta_y=dz、another_dz=dz2
//   → 0xA5 state[12] = {x,y,z,yaw,vx,vy,vz,v_yaw,r1,r2,dz,dz2}
//
// 盲跟状态机的转移条件与阈值语义零改动（MUST NOT 约束）；时间统一由调用方以
// double 秒传入（插件用 timetool::now()，测试用罐头时刻），选择器内部不取时钟。
// 遥测（G20）：状态转移写入事件队列，由插件侧 LOG(INFO)（替代原 /tracker/rear_debug）。

#include <cstdint>
#include <string>
#include <vector>

#include "type/ECSData.hpp"
#include "type/FireResult.hpp"
#include "type/GimbalState.hpp"
#include "type/TrackResult.hpp"

namespace fire_control
{

// ---- 参数（rm_serial_driver.cpp:128-141 全量枚举，G12） ----------------------
struct SelectorParams
{
    double front_fresh_timeout = 0.25;                    // target_timeout_sec_
    double rear_camera_yaw_offset = 3.14159265358979323846; // 后端外参：相机安装偏航 π
    double rear_lock_rel_yaw_th = 15.0 * 3.14159265358979323846 / 180.0;
    double rear_handoff_done_th = 5.0 * 3.14159265358979323846 / 180.0;
    double rear_handoff_timeout_sec = 2.0;
    int rear_lock_confirm_frames = 3;
    double rear_target_default_radius = 0.26;
};

// ---- 后端装甲观测（后端相机光学系；对齐原 Armor.msg 消费字段） ----------------
struct RearArmorObservation
{
    std::string number;                    // "1".."5"/"guard"/"base"/"outpost"/""
    std::string type;                      // "small"/"large"
    double cam_x = 0.0;                    // 光学系位置（rearArmorYawInCamera/Range 消费）
    double cam_y = 0.0;
    double cam_z = 1.0;
    double distance_to_image_center = 0.0; // 像素距离（仅相对比较，选最近装甲）
};

// ---- 选择结果目标（auto_aim_interfaces::msg::Target 语义镜像，0xA5 全字段） ---
struct SelectedTarget
{
    bool tracking = false;
    std::string id;
    int armors_num = 0;
    double x = 0.0, y = 0.0, z = 0.0;      // position
    double vx = 0.0, vy = 0.0, vz = 0.0;   // velocity
    double yaw = 0.0, v_yaw = 0.0;
    double radius_1 = 0.0, radius_2 = 0.0;
    double dz = 0.0, dz2 = 0.0;
};

enum class RearHandoffState
{
    IDLE,
    ACQUIRING,
    HANDOFF
};

class TargetSelector
{
public:
    explicit TargetSelector(const SelectorParams &params = {});

    // ---- 纯映射工具（单测口径） ----
    // 前端 TrackResult → SelectedTarget（12 维映射，空 aims 视为不跟踪）
    static SelectedTarget fromFrontTrack(const TrackResult &track);
    // id 字符串 → uint8（kTargetIdMap 查表；未知 id 抛 std::out_of_range，
    // 对齐原 ID_UNIT8_MAP.at() 语义，rm_serial_driver.cpp:510-512）
    static std::uint8_t encodeTargetId(const std::string &id);
    // guessArmorCount（rm_serial_driver.cpp:49-54）：outpost→3，其余→4
    static std::uint8_t guessArmorCount(const std::string &number, const std::string &type);

    // ---- 事件输入（每个事件触发一次重选并返回 FireResult，对齐原
    //      updateFrontTarget/updateRearArmors 末尾的 publishSelectedTarget） ----
    // GimbalState 到达（0x5E）：has_gimbal_state_ 置位后永不回落（对齐原语义）
    void updateGimbalState(const GimbalState &state);
    // 前端 target 到达，now_sec 为到达时刻（秒）
    FireResult updateFrontTarget(const TrackResult &track, double now_sec, AimMode mode);
    // 后端装甲帧到达（armors 可为空 = 检测无目标）
    FireResult updateRearArmors(const std::vector<RearArmorObservation> &armors,
                                double now_sec, AimMode mode);

    // ---- 遥测 / 测试观察口 ----
    RearHandoffState rearHandoffState() const { return rear_handoff_state_; }
    static const char *rearHandoffStateName(RearHandoffState state);
    bool hasGimbalState() const { return has_gimbal_state_; }
    const GimbalState &gimbalState() const { return gimbal_; }
    bool rearAllowFireLatch() const { return latest_rear_target_allow_fire_; }
    const std::string &rearLockedId() const { return rear_locked_id_; }
    double rearHandoffYaw() const { return rear_handoff_yaw_; }
    int rearCandidateConfirmCount() const { return rear_candidate_confirm_count_; }
    double rearCandidateRelYaw() const { return rear_candidate_rel_yaw_; }
    const SelectedTarget &latestRearTarget() const { return latest_rear_target_; }
    FireResult::SelectionSource lastSelectionSource() const { return last_selection_source_; }
    bool lastSelectionTracking() const { return last_selection_tracking_; }
    // 取走并清空状态转移事件（G20：每次转移一行）
    std::vector<std::string> drainEvents();

private:
    // publishSelectedTarget 移植：新鲜度裁决 + allow_fire 锁存 + 选择来源
    FireResult select(double now_sec, AimMode mode);
    void resetRearHandoff(const char *reason);
    void pushEvent(const std::string &event);

    SelectorParams params_;

    // GimbalState 门控（rm_serial_driver.cpp:566-574, 391-395）
    bool has_gimbal_state_ = false;
    GimbalState gimbal_{};

    // 最新前端/后端目标与到达时刻（rm_serial_driver.cpp:165-168）
    SelectedTarget latest_front_target_;
    double latest_front_target_time_ = 0.0;
    SelectedTarget latest_rear_target_;
    double latest_rear_target_time_ = 0.0;
    bool latest_rear_target_allow_fire_ = false;  // 0xA5 allow_fire 锁存（:169, :517）

    // 盲跟状态机（rm_serial_driver.hpp:175-190 全字段）
    RearHandoffState rear_handoff_state_ = RearHandoffState::IDLE;
    std::string rear_candidate_id_;
    std::string rear_candidate_type_;
    double rear_candidate_rel_yaw_ = 0.0;
    int rear_candidate_confirm_count_ = 0;
    std::string rear_locked_id_;
    std::string rear_locked_type_;
    double rear_handoff_yaw_ = 0.0;
    double rear_handoff_start_time_ = 0.0;

    // 遥测事件（连续相同事件去重）
    std::vector<std::string> events_;
    std::string last_event_;

    // 最近一次选择结果（插件限频遥测）
    FireResult::SelectionSource last_selection_source_ = FireResult::SelectionSource::None;
    bool last_selection_tracking_ = false;
};

} // namespace fire_control
