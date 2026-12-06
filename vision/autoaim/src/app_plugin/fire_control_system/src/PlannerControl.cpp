// PlannerControl 插件实现 —— 前后目标选择与发火决策（T7）。
//
// 参考（行为对齐源）:
//   /home/ben/VSG/reference/rm_vision_ws/src/rm_serial_driver/src/rm_serial_driver.cpp
//     updateFrontTarget (:550-555) / updateRearArmors (:557-733) /
//     publishSelectedTarget (:735-762) —— 算法本体在 fire_control::TargetSelector
//
// 后端装甲观测口径：NNArmorInfo（T1 冻结类型）不携带 3D 位姿，插件侧用后端
// 内参对 end_points 质心做单位深度反投影（光学系）：
//   - 航向角 rel_yaw = atan2(-(u-cx)/fx, 1) 与真实相机系航向严格相等 ——
//     盲跟状态机与 handoff yaw（big_yaw_abs + π + rel_yaw）零偏差；
//   - range 为归一化深度（|p|≈1），合成目标 x/y 幅值与原 PnP 距离有倍率偏差
//     （后端选择恒 allow_fire=false，仅用于云台引导；偏差记录在
//     docs/MIGRATION_NOTES.md，T9 汇总）。

#include "PlannerControl.hpp"

#include <chrono>
#include <cmath>
#include <utility>

#include "class_loader.hpp"
#include "common/json.hpp"
#include "common/math.hpp"
#include "common/paths.hpp"
#include "common/time.hpp"
#include "fire_control/power_rune_cmd.hpp"
#include "power_rune_interface.hpp"
#include "time/time.hpp"

#include "type/ArmorClass.hpp"

namespace app_plugin
{
namespace
{

constexpr double kRadToDeg = 180.0 / M_PI;

template <typename Ptr, typename Factory>
void ensureFoxglovePublisher(Ptr & pub, const char * module, const char * key, Factory && create)
{
    if (!pub && foxglove_viz::viz::topic_enabled(module, key))
        pub = create();
}

// 装甲数字名表：来源为权威头 type/ArmorClass.hpp 的 kArmorClassNames
// （NNArmorInfo::num = 表索引）。历史上此处曾本地镜像一份名表以避免
// 链接 NNdetect_lib 引入 OpenVINO 依赖；权威头无任何重依赖，镜像已删除。

const char *selectionName(FireResult::SelectionSource source)
{
    switch (source)
    {
        case FireResult::SelectionSource::Front:
            return "front";
        case FireResult::SelectionSource::Rear:
            return "rear";
        default:
            return "none";
    }
}

int64_t armorNumberToInt(const std::string & number)
{
    if (number == "guard")
        return 0;
    if (number == "1")
        return 1;
    if (number == "2")
        return 2;
    if (number == "3")
        return 3;
    if (number == "4")
        return 4;
    if (number == "5")
        return 5;
    if (number == "outpost")
        return 6;
    if (number == "base")
        return 7;
    return -1;
}

} // namespace

void PlannerControl::declare(app::Context &context)
{
    // 覆盖基类默认端点（合法性先例：SingleCameraManager/RmReceiveDecoder override，
    // 见 src/core/app/context/README.md）——全部使用编译期 topic 常量（G1/G6）。
    context.declare_input_channel<ECSData>(this, plugin_topics::kEcs);
    context.declare_input_buffer<TrackResult>(this, plugin_topics::kTrack);
    context.declare_input_buffer<InputFrameWithNNResults>(this, plugin_topics::kNnRear);
    context.declare_input_channel<GimbalState>(this, plugin_topics::kGimbalState);
    context.declare_input_channel<ControlSignal>(this, plugin_topics::kControl);
    context.declare_output_buffer<FireResult>(this, plugin_topics::kFire);

    // 配置解析 + 校验（G8 #1：主线程 fail-fast，异常干净中止启动）
    const auto config = fire_control::load_config(fire_control::default_config_path());
    selector_params_ = config.params;
    rune_ballistics_ = config.rune;
    rune_engine_ = config.rune_engine;
    const auto camera_info_path = fire_control::executable_root() / config.rear_camera_info_path;
    rear_intrinsics_ = fire_control::load_rear_intrinsics(camera_info_path);
    selector_ = fire_control::TargetSelector(selector_params_);

    // 大符弹道常数跨配置断言（弹速漂移防线）：bullet_speed/gravity 的权威 =
    // TrackerManager.json rune 块。此处打开权威 json 与自身 config.rune 比对，
    // 不一致 = 两条计算链（tracker 预测 / fire-control 发火）用不同弹道打弹 →
    // 拒绝启动。同缝隙顺带读 rune.resistance 注入 rune_ballistics_（权威单处，
    // PlannerControl.json 不重复该键）。
    const std::filesystem::path tracker_cfg_path = common::pluginConfigPath("TrackerManager.json");
    cv::FileStorage tracker_fs;
    try
    {
        tracker_fs.open(tracker_cfg_path.string(), cv::FileStorage::READ);
    }
    catch (const cv::Exception &e)
    {
        throw std::runtime_error("[PlannerControl] malformed authoritative config '" +
                                 tracker_cfg_path.string() + "': " + e.what());
    }
    if (!tracker_fs.isOpened())
        throw std::runtime_error("[PlannerControl] failed to open authoritative config: " +
                                 tracker_cfg_path.string());
    const cv::FileNode tracker_rune = tracker_fs["rune"];
    if (tracker_rune.empty() || !tracker_rune.isMap())
        throw std::runtime_error("[PlannerControl] authoritative config '" +
                                 tracker_cfg_path.string() + "': missing mapping 'rune'");
    const double auth_bullet_speed =
        common::readRequired<double>(tracker_rune, "bullet_speed", "rune", "TrackerManager");
    const double auth_gravity =
        common::readRequired<double>(tracker_rune, "gravity", "rune", "TrackerManager");
    const double auth_resistance =
        common::readRequired<double>(tracker_rune, "resistance", "rune", "TrackerManager");
    if (auth_bullet_speed != rune_ballistics_.bullet_speed ||
        auth_gravity != rune_ballistics_.gravity)
        throw std::runtime_error(
            "PlannerControl: rune bullet_speed/gravity disagree with TrackerManager.json "
            "(authoritative) — ballistic model would split (planner bullet_speed=" +
            std::to_string(rune_ballistics_.bullet_speed) + " gravity=" +
            std::to_string(rune_ballistics_.gravity) + " vs tracker bullet_speed=" +
            std::to_string(auth_bullet_speed) + " gravity=" + std::to_string(auth_gravity) + ")");
    rune_ballistics_.resistance = auth_resistance;

    // rune_engine 跨配置一致断言（照抄上方 bullet_speed/gravity 交叉断言模式）：
    // TrackerManager.json 的 rune_engine 与 PlannerControl.json 必须同值——否则
    // tracker 的 process_power_rune 产出 get_rune_data 与 planner 的消费链解耦，
    // 两条 rune 链各自为政 → 拒绝启动。缺省/未知值按 legacy（同 tracker 语义）。
    std::string tracker_rune_engine = "legacy";
    const cv::FileNode tracker_re = tracker_fs["rune_engine"];
    if (!tracker_re.empty() && tracker_re.isString())
    {
        tracker_re >> tracker_rune_engine;
        if (tracker_rune_engine != "legacy" && tracker_rune_engine != "power_rune")
            tracker_rune_engine = "legacy";
    }
    if (tracker_rune_engine != rune_engine_)
        throw std::runtime_error(
            "[PlannerControl] rune_engine disagree with TrackerManager.json (authoritative) — "
            "the two rune chains would diverge: planner rune_engine='" + rune_engine_ +
            "' vs tracker rune_engine='" + tracker_rune_engine +
            "'. Set both to the same value ('legacy' or 'power_rune').");

    LOG(INFO) << "[PlannerControl] config ok: front_fresh_timeout="
              << selector_params_.front_fresh_timeout
              << " rear_camera_yaw_offset=" << selector_params_.rear_camera_yaw_offset
              << " rear_lock_rel_yaw_th=" << selector_params_.rear_lock_rel_yaw_th
              << " rear_handoff_done_th=" << selector_params_.rear_handoff_done_th
              << " rear_handoff_timeout_sec=" << selector_params_.rear_handoff_timeout_sec
              << " rear_lock_confirm_frames=" << selector_params_.rear_lock_confirm_frames
              << " rear_target_default_radius=" << selector_params_.rear_target_default_radius
              << " rear_camera_info=" << camera_info_path.string()
              << " (fx=" << rear_intrinsics_.fx << " fy=" << rear_intrinsics_.fy << ")"
              << " rune(bullet_speed=" << rune_ballistics_.bullet_speed
              << " gravity=" << rune_ballistics_.gravity << ")"
              << " rune_engine=" << rune_engine_;
}

std::vector<fire_control::RearArmorObservation>
PlannerControl::makeRearObservations(const InputFrameWithNNResults &frame) const
{
    std::vector<fire_control::RearArmorObservation> observations;
    observations.reserve(frame.nn_armor_infos.size());

    for (const auto &armor : frame.nn_armor_infos)
    {
        fire_control::RearArmorObservation observation;
        observation.number = (armor.num >= 0 && armor.num < kArmorClassCount)
                                 ? kArmorClassNames[armor.num]
                                 : "";
        observation.type = armor.size == 1 ? "large" : "small";

        // end_points 质心（全图坐标）
        double u = rear_intrinsics_.cx, v = rear_intrinsics_.cy;
        if (!armor.end_points.empty())
        {
            u = 0.0;
            v = 0.0;
            for (const auto &point : armor.end_points)
            {
                u += point.x;
                v += point.y;
            }
            u /= static_cast<double>(armor.end_points.size());
            v /= static_cast<double>(armor.end_points.size());
        }

        // 单位深度反投影（光学系 x 右 / y 下 / z 前）——见文件头口径说明
        observation.cam_x = (u - rear_intrinsics_.cx) / rear_intrinsics_.fx;
        observation.cam_y = (v - rear_intrinsics_.cy) / rear_intrinsics_.fy;
        observation.cam_z = 1.0;

        // 距图像中心像素距离（仅有相对比较语义；图像可用时用真实图像中心）
        const double center_u = frame.input_frame.img.empty() ? rear_intrinsics_.cx
                                    : frame.input_frame.img.cols * 0.5;
        const double center_v = frame.input_frame.img.empty() ? rear_intrinsics_.cy
                                    : frame.input_frame.img.rows * 0.5;
        observation.distance_to_image_center = std::hypot(u - center_u, v - center_v);

        observations.push_back(std::move(observation));
    }
    return observations;
}

FireResult PlannerControl::makeRuneFire(const TrackResult & track, AimMode mode) const
{
    FireResult fire;
    fire.mode = mode;

    if (track.rune.is_tracking)
    {
        const Eigen::Vector3d target = track.rune.state.head(3);
        const double current_yaw = has_ecs_ ? last_ecs_.yaw : 0.0;
        // rm_vision solveGimbalCmd parity: gimbal RPY pitch is NEGATED.
        const double current_pitch = has_ecs_ ? -last_ecs_.pitch : 0.0;
        fire.rune_cmd =
            fire_control::computeRuneCmd(target, current_yaw, current_pitch, rune_ballistics_);
    }
    else
    {
        // rune_solver_node timerCallback not-tracking parity: distance = -1 sentinel.
        fire.rune_cmd.yaw = 0.0;
        fire.rune_cmd.pitch = 0.0;
        fire.rune_cmd.yaw_diff = 0.0;
        fire.rune_cmd.pitch_diff = 0.0;
        fire.rune_cmd.distance = -1.0;
        fire.rune_cmd.fire_advice = false;
    }
    fire.is_find_buff = track.rune.is_tracking;
    return fire;
}

void PlannerControl::process(const app::Context &context)
{
    // 整体 try/catch：任何异常不得逃出 process()（G8 #3）
    try
    {
        // 首帧懒建端点成员缓存（Publisher/Subscriber 持有引用不可重绑，emplace 原地构造）
        if (!track_sub_)
        {
            track_sub_.emplace(context.get_buffer_subscriber<TrackResult>(this, plugin_topics::kTrack));
            rear_sub_.emplace(
                context.get_buffer_subscriber<InputFrameWithNNResults>(this, plugin_topics::kNnRear));
            fire_pub_.emplace(context.get_buffer_publisher<FireResult>(this, plugin_topics::kFire));
            ecs_sub_.emplace(context.get_channel_subscriber<ECSData>(this, plugin_topics::kEcs));
            gimbal_sub_.emplace(
                context.get_channel_subscriber<GimbalState>(this, plugin_topics::kGimbalState));
            control_sub_.emplace(
                context.get_channel_subscriber<ControlSignal>(this, plugin_topics::kControl));
        }

        // G13 阻塞契约：唯一阻塞点 = track wait_pop（帧事件驱动）
        TrackResult track = track_sub_->wait_pop();
        const double now = common::toEpochSeconds(timetool::now());

        // 非阻塞轮询（每轮至多一个阻塞输入，其余全部 try）
        if (const auto gimbal = gimbal_sub_->try_get_new())
            selector_.updateGimbalState(*gimbal);
        if (const auto control = control_sub_->try_get_new())
        {
            if (!previous_rune_enable_.has_value() || *previous_rune_enable_ != control->rune_enable)
            {
                previous_rune_enable_ = control->rune_enable;
                LOG(INFO) << "[PlannerControl] rune_enable cache = "
                          << (control->rune_enable ? 1 : 0);
            }
            rune_enable_ = control->rune_enable;
        }
        if (const auto ecs = ecs_sub_->try_get_new())
        {
            last_ecs_ = *ecs;
            has_ecs_ = true;
        }
        const AimMode mode = has_ecs_ ? last_ecs_.mode : track.mode;

        // G19：rune 分支 mode 门控最前——rune mode 直接走 0xA6 弹道，跳过选靶
        // 状态机；AutoAim 此处零执行（rune_fire_count_ 恒 0，单测+日志断言）。
        if (rune::isRuneMode(mode))
        {
            FireResult fire;
            if (rune_engine_ == "power_rune")
            {
                // T4 power_rune 分支：get_rune_data → make_power_rune_cmd 映射。
                // is_big 取 T3 检测侧闩锁值（TrackResult.rune.is_big）。
                const bool is_big = track.rune.is_big;
                power_rune::RuneSendData send;
                try
                {
                    // 线程契约（RP-26Rune docs/README.md:89-91）：get_rune_data 仅由
                    // 本插件的 process 线程调用——power_rune 接口单实例全局态，同刻
                    // 仅一条 rune 链活跃。try/catch 接不住 NaN（RuneSendData.yaw/pitch
                    // 为 float，收敛前可为 NaN），NaN 由 make_power_rune_cmd 的 isfinite
                    // 防护兜底。
                    send = power_rune::get_rune_data(is_big);
                }
                catch (...)
                {
                    LOG(WARNING) << "[PlannerControl] get_rune_data threw — "
                                    "rune_cmd zero-filled";
                    send = power_rune::RuneSendData{};
                }
                fire.mode = mode;
                fire.rune_cmd = fire_control::make_power_rune_cmd(send, last_ecs_, has_ecs_);
                fire.is_find_buff = send.is_find_buff != 0;
            }
            else
            {
                fire = makeRuneFire(track, mode);
            }
            fire_pub_->push(std::move(fire));
            ++rune_fire_count_;
            if (rune_fire_count_ == 1 || rune_fire_count_ % 100 == 0)
                LOG(INFO) << "[PlannerControl] rune fire #" << rune_fire_count_
                          << " tracking=" << (track.rune.is_tracking ? 1 : 0)
                          << " is_big=" << (track.rune.is_big ? 1 : 0);
            return;
        }

        // 后端装甲帧：try_pop 非阻塞排空（无后端插件时永空，合法空转）
        while (const auto rear_frame = rear_sub_->try_pop())
        {
            const auto rear_obs = makeRearObservations(*rear_frame);
            selector_.updateRearArmors(rear_obs, now, mode);
            publishRearObs(rear_obs);
        }

        // 前端 target 事件 → 重选 → 发布（对齐 updateFrontTarget→publishSelectedTarget）
        FireResult fire = selector_.updateFrontTarget(track, now, mode);
        fire_pub_->push(std::move(fire));
        ++fire_count_;

        // Foxglove 后端遥测：状态曲线 + 3D 指向（config/visualize.json modules.rear.* 门控）
        publishRearState();
        publishRearScene();

        // G20 遥测：盲跟状态转移即时 INFO（替代原 /tracker/rear_debug 话题）
        for (const auto &event : selector_.drainEvents())
            LOG(INFO) << "[PlannerControl][rear] " << event;

        // G20 遥测：选靶结果限频 INFO（1 Hz，替代原 /tracker/target 可观测性）
        const auto steady_now = std::chrono::steady_clock::now();
        if (steady_now - last_selection_log_ >= std::chrono::seconds(1))
        {
            last_selection_log_ = steady_now;
            LOG(INFO) << "[PlannerControl] selection: source="
                      << selectionName(selector_.lastSelectionSource())
                      << " tracking=" << (selector_.lastSelectionTracking() ? 1 : 0)
                      << " allow_fire=" << (selector_.rearAllowFireLatch() ? 1 : 0)
                      << " rear_state="
                      << fire_control::TargetSelector::rearHandoffStateName(
                             selector_.rearHandoffState())
                      << " has_gimbal_state=" << (selector_.hasGimbalState() ? 1 : 0)
                      << " fire_count=" << fire_count_;
        }
    }
    catch (const std::exception &e)
    {
        LOG(WARNING) << "[PlannerControl] exception in process() (suppressed): " << e.what();
    }
    catch (...)
    {
        LOG(WARNING) << "[PlannerControl] unknown exception in process() (suppressed)";
    }
}

void PlannerControl::publishRearObs(
    const std::vector<fire_control::RearArmorObservation> & observations)
{
    ensureFoxglovePublisher(rear_obs_pub_, "rear", "obs", [] {
        return foxglove_viz::global_foxglove_server()
            .create_publisher<int64_t,
                              std::vector<int64_t>,
                              std::vector<bool>,
                              std::vector<double>,
                              std::vector<double>,
                              std::vector<double>,
                              std::vector<double>>(
                "/rear_obs",
                {"det_count", "armor_id", "is_large", "cam_x", "cam_y", "rel_yaw_deg", "dist_px"});
    });
    if (!rear_obs_pub_)
        return;

    std::vector<int64_t> armor_ids;
    std::vector<bool> is_large;
    std::vector<double> cam_x;
    std::vector<double> cam_y;
    std::vector<double> rel_yaw_deg;
    std::vector<double> dist_px;

    const std::size_t n = observations.size();
    armor_ids.reserve(n);
    is_large.reserve(n);
    cam_x.reserve(n);
    cam_y.reserve(n);
    rel_yaw_deg.reserve(n);
    dist_px.reserve(n);

    for (const auto & obs : observations)
    {
        armor_ids.push_back(armorNumberToInt(obs.number));
        is_large.push_back(obs.type == "large");
        cam_x.push_back(obs.cam_x);
        cam_y.push_back(obs.cam_y);
        rel_yaw_deg.push_back(std::atan2(-obs.cam_x, obs.cam_z) * kRadToDeg);
        dist_px.push_back(obs.distance_to_image_center);
    }

    rear_obs_pub_->publish(
        static_cast<int64_t>(n), armor_ids, is_large, cam_x, cam_y, rel_yaw_deg, dist_px);
}

void PlannerControl::publishRearState()
{
    ensureFoxglovePublisher(rear_state_pub_, "rear", "state", [] {
        return foxglove_viz::global_foxglove_server()
            .create_publisher<int64_t, int64_t, int64_t,
                              bool, bool, bool, bool,
                              double, double, double, double,
                              double, double>(
                "/rear_state",
                {"rear_state", "confirm_count", "selection_source",
                 "rear_tracking", "allow_fire", "has_gimbal_state", "small_yaw_ready",
                 "big_yaw_deg", "candidate_rel_yaw_deg", "handoff_yaw_deg", "yaw_err_deg",
                 "target_x", "target_y"});
    });
    if (!rear_state_pub_)
        return;

    const auto state = selector_.rearHandoffState();
    const auto & gimbal = selector_.gimbalState();
    const auto & rear_target = selector_.latestRearTarget();

    const double yaw_err_deg =
        (state == fire_control::RearHandoffState::HANDOFF && selector_.hasGimbalState())
            ? std::abs(common::wrapAngle(gimbal.big_yaw_abs - selector_.rearHandoffYaw())) * kRadToDeg
            : 0.0;

    rear_state_pub_->publish(
        static_cast<int64_t>(state),
        static_cast<int64_t>(selector_.rearCandidateConfirmCount()),
        static_cast<int64_t>(selector_.lastSelectionSource()),
        rear_target.tracking,
        selector_.rearAllowFireLatch(),
        selector_.hasGimbalState(),
        gimbal.small_yaw_ready,
        gimbal.big_yaw_abs * kRadToDeg,
        selector_.rearCandidateRelYaw() * kRadToDeg,
        selector_.rearHandoffYaw() * kRadToDeg,
        yaw_err_deg,
        rear_target.x,
        rear_target.y);
}

void PlannerControl::publishRearScene()
{
    ensureFoxglovePublisher(rear_scene_pub_, "rear", "scene", [] {
        return foxglove_viz::global_foxglove_server()
            .create_entity_publisher("/scene_rear", "odom", "rear_target");
    });
    if (!rear_scene_pub_)
        return;

    const auto state = selector_.rearHandoffState();
    const bool active =
        selector_.hasGimbalState() && state != fire_control::RearHandoffState::IDLE;

    if (active)
    {
        const auto now = std::chrono::steady_clock::now();
        if (now - last_rear_scene_pub_ < std::chrono::milliseconds(33))
            return;
        last_rear_scene_pub_ = now;

        const auto & gimbal = selector_.gimbalState();
        const auto & rear_target = selector_.latestRearTarget();
        const bool is_handoff = (state == fire_control::RearHandoffState::HANDOFF);

        const double aim_yaw = is_handoff
            ? selector_.rearHandoffYaw()
            : common::wrapAngle(gimbal.big_yaw_abs + selector_params_.rear_camera_yaw_offset +
                                selector_.rearCandidateRelYaw());

        foxglove::schemas::SceneEntity entity;

        foxglove::schemas::ArrowPrimitive arrow;
        foxglove::schemas::Pose arrow_pose;
        arrow_pose.position = {.x = 0.0, .y = 0.0, .z = 0.25};
        arrow_pose.orientation = {
            .x = 0.0, .y = 0.0, .z = std::sin(aim_yaw * 0.5), .w = std::cos(aim_yaw * 0.5)};
        arrow.pose = arrow_pose;
        arrow.shaft_length = 1.5;
        arrow.shaft_diameter = 0.04;
        arrow.head_length = 0.18;
        arrow.head_diameter = 0.10;
        arrow.color = is_handoff
            ? foxglove::schemas::Color{.r = 1.0, .g = 0.45, .b = 0.0, .a = 1.0}
            : foxglove::schemas::Color{.r = 1.0, .g = 0.9, .b = 0.1, .a = 0.9};
        entity.arrows.push_back(arrow);

        const double marker_x = is_handoff && rear_target.tracking
            ? rear_target.x : 1.7 * std::cos(aim_yaw);
        const double marker_y = is_handoff && rear_target.tracking
            ? rear_target.y : 1.7 * std::sin(aim_yaw);

        if (is_handoff && rear_target.tracking)
        {
            foxglove::schemas::SpherePrimitive sphere;
            foxglove::schemas::Pose sphere_pose;
            sphere_pose.position = {.x = marker_x, .y = marker_y, .z = 0.25};
            sphere.pose = sphere_pose;
            sphere.size = {.x = 0.18, .y = 0.18, .z = 0.18};
            sphere.color = {.r = 1.0, .g = 0.35, .b = 0.0, .a = 0.95};
            entity.spheres.push_back(sphere);
        }

        foxglove::schemas::TextPrimitive label;
        foxglove::schemas::Pose label_pose;
        label_pose.position = {.x = marker_x, .y = marker_y, .z = 0.55};
        label.pose = label_pose;
        label.billboard = true;
        label.font_size = 0.16;
        label.color = {.r = 1.0, .g = 0.85, .b = 0.3, .a = 1.0};
        if (is_handoff)
        {
            label.text = "REAR HANDOFF id=" + selector_.rearLockedId();
        }
        else
        {
            label.text = "REAR ACQ (" + std::to_string(selector_.rearCandidateConfirmCount()) +
                         "/" + std::to_string(selector_params_.rear_lock_confirm_frames) + ")";
        }
        entity.texts.push_back(label);

        rear_scene_pub_->publish_entity(std::move(entity));
        rear_scene_visible_ = true;
    }
    else if (rear_scene_visible_)
    {
        rear_scene_pub_->delete_entity();
        rear_scene_visible_ = false;
    }
}

} // namespace app_plugin

REGISTER_PLUGIN("PlannerControl", app_plugin::PlannerControl)
