#pragma once

// PlannerControl 插件 —— 前后目标选择与发火决策（T7）。
//
// 端点（declare override，编译期 topic 常量，G1/G6）：
//   in  channel ECSData               (kEcs)         模式/姿态快照（try 轮询）
//   in  buffer  TrackResult           (kTrack)       前端跟踪目标（唯一阻塞源）
//   in  buffer  InputFrameWithNNResults (kNnRear)     后端检测装甲（try 轮询，永空合法）
//   in  channel GimbalState           (kGimbalState) 盲跟硬门控（try 轮询）
//   in  channel ControlSignal         (kControl)     rune_enable 缓存（try 轮询）
//   out buffer  FireResult            (kFire)        选靶+发火决策
//
// 阻塞契约（G13）：仅阻塞于 track wait_pop（帧事件驱动，对齐原
// publishSelectedTarget 由前端 target 到达触发）；其余输入全部 try 轮询。
// 错误契约（G8）：declare() 配置解析校验 fail-fast；process() 整体 try/catch，
// 后端 buffer 永空（无 RearCameraManager 配置）时正常空转不抛错。

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <glog/logging.h>

#include "FireControlSystem.hpp"
#include "fire_control/planner_config.hpp"
#include "fire_control/rune_ballistics.hpp"
#include "fire_control/target_selector.hpp"
#include "foxglove_viz/foxglove_viz.hpp"
#include "foxglove_viz/viz_config.hpp"
#include "plugin_topics.hpp"
#include "rune/rune_mode.hpp"
#include "type/ControlSignal.hpp"
#include "type/ECSData.hpp"
#include "type/GimbalState.hpp"
#include "type/InputFrameWithNNResults.hpp"

namespace app_plugin
{

class PlannerControl final : public FireControlSystem
{
public:
    void declare(app::Context & context) override;
    void process(const app::Context & context) override;

private:
    // nn_rear 帧装甲 → 盲跟观测（后端内参反投影；见 .cpp 头注释的口径说明）
    std::vector<fire_control::RearArmorObservation>
    makeRearObservations(const InputFrameWithNNResults & frame) const;

    // rune 分支（T11c）：TrackResult.rune → ResistanceCompensator → rune_cmd。
    // 仅 rune mode 调用（G19：AutoAim 零执行）。
    FireResult makeRuneFire(const TrackResult & track, AimMode mode) const;

    // Foxglove 后端遥测（config/visualize.json modules.rear.* 门控，热重载）
    void publishRearObs(const std::vector<fire_control::RearArmorObservation> & observations);
    void publishRearState();
    void publishRearScene();

    // ---- 配置（declare() 阶段解析校验） ----
    fire_control::SelectorParams selector_params_{};
    fire_control::RearCameraIntrinsics rear_intrinsics_{};
    fire_control::RuneBallisticsConfig rune_ballistics_{};
    std::string rune_engine_ = "legacy";     // rune 链开关（T4；declare 断言后缓存）

    // ---- 选靶状态机（纯函数核心） ----
    fire_control::TargetSelector selector_{};

    // ---- 端点成员缓存（G8 #4：多实例安全，禁止函数级 static） ----
    std::optional<LatestBuffer<TrackResult>::Subscriber> track_sub_;
    std::optional<LatestBuffer<InputFrameWithNNResults>::Subscriber> rear_sub_;
    std::optional<LatestBuffer<FireResult>::Publisher> fire_pub_;
    std::optional<LatestChannel<ECSData>::Subscriber> ecs_sub_;
    std::optional<LatestChannel<GimbalState>::Subscriber> gimbal_sub_;
    std::optional<LatestChannel<ControlSignal>::Subscriber> control_sub_;

    // ---- 运行态缓存 ----
    ECSData last_ecs_{};
    bool has_ecs_ = false;
    bool rune_enable_ = false;                 // control channel 缓存（T11 rune 分支消费）
    std::optional<bool> previous_rune_enable_; // 变更日志用

    // ---- 遥测限频（G20：状态转移即时 INFO；选靶结果限频 INFO） ----
    std::chrono::steady_clock::time_point last_selection_log_{};
    std::uint64_t fire_count_ = 0;
    std::uint64_t rune_fire_count_ = 0;        // G19 行为保全计数器（AutoAim 恒 0）

    // ---- Foxglove 后端可视化 publisher（懒创建、成员缓存，见 foxglove_viz README §5.1） ----
    foxglove_viz::DataPublisher<
        int64_t,
        std::vector<int64_t>,
        std::vector<bool>,
        std::vector<double>,
        std::vector<double>,
        std::vector<double>,
        std::vector<double>>::Ptr rear_obs_pub_;
    foxglove_viz::DataPublisher<
        int64_t, int64_t, int64_t,
        bool, bool, bool, bool,
        double, double, double, double,
        double, double>::Ptr rear_state_pub_;
    foxglove_viz::EntityPublisher::Ptr rear_scene_pub_;
    std::chrono::steady_clock::time_point last_rear_scene_pub_{};
    bool rear_scene_visible_ = false;
};

} // namespace app_plugin
