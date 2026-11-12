// SimGimbalRx —— 仿真版 ReceiveDecoder。
//
// 实车: 串口收 MCU 的 0x5A/0x5E/0x5B-0x5D，发布 ecs / control / referee / gimbal_state。
// 仿真: 读 rm_aim_sim 的 state.json，发布同样四个通道，下游插件无感知。
//
// 与真 ReceiveDecoder / MockReceiveDecoder 声明相同的四个 LatestChannel 输出，
// Context 对 LatestChannel 强制至多一个生产者，所以它们不能出现在同一个 profile 里。
//
// 字段映射:
//   ECSData.yaw/pitch  <- gimbal 实际角（0x5A 里 yaw=small_yaw_abs, pitch=-陀螺仪pitch，
//                         即 yaw 左正、pitch 下为正，与仿真约定一致，直接使用）
//   ECSData.enemy_color <- appearance.team（靶车阵营就是敌方色）
//   referee.team_color  <- 靶车阵营的反色（我方色）
//   ControlSignal.reset_tracker <- 会话/车型/相机标定变化（含暂停、重置）

#include <chrono>
#include <memory>
#include <optional>
#include <thread>

#include <glog/logging.h>

#include "ReceiveDecoder.hpp"
#include "class_loader.hpp"
#include "plugin_topics.hpp"
#include "sim_hub.hpp"
#include "type/ControlSignal.hpp"
#include "type/ECSData.hpp"
#include "type/GimbalState.hpp"
#include "type/RefereeData.hpp"

namespace sim_plugin
{

namespace
{

// 与 MCU 复位位保持语义一致: 会话变化后连续 10 次发布都带 reset_tracker，
// 下游轮询慢一点也不会错过。
constexpr int kResetHoldPublications = 10;

MyColor enemyColorOf(const std::string &team)
{
    return team == "blue" ? MyColor::Blue : MyColor::Red;
}

} // namespace

class SimGimbalRx final : public ReceiveDecoder
{
public:
    void declare(app::Context &context) override
    {
        context.declare_output_channel<ECSData>(this, plugin_topics::kEcs);
        context.declare_output_channel<ControlSignal>(this, plugin_topics::kControl);
        context.declare_output_channel<RefereeData>(this, plugin_topics::kReferee);
        context.declare_output_channel<GimbalState>(this, plugin_topics::kGimbalState);

        SimHub::instance().configure(); // fail-fast: 配置错误在线程启动前中止
        LOG(INFO) << "[SimGimbalRx] declare OK (simulator replaces serial ReceiveDecoder)";
    }

    void process(const app::Context &context) override
    {
        try
        {
            if (!ecs_pub_)
            {
                ecs_pub_.emplace(context.get_channel_publisher<ECSData>(this, plugin_topics::kEcs));
                control_pub_.emplace(context.get_channel_publisher<ControlSignal>(this, plugin_topics::kControl));
                referee_pub_.emplace(context.get_channel_publisher<RefereeData>(this, plugin_topics::kReferee));
                gimbal_pub_.emplace(context.get_channel_publisher<GimbalState>(this, plugin_topics::kGimbalState));
            }

            SimHub &hub = SimHub::instance();
            const auto client = hub.client();
            if (!client)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                return;
            }

            const auto now = std::chrono::steady_clock::now();
            if (!client->pollState())
            {
                if (last_new_state_ != std::chrono::steady_clock::time_point{} &&
                    now - last_new_state_ > std::chrono::seconds(5))
                {
                    hub.drop("simulator state stopped for 5 s");
                    last_new_state_ = {};
                    last_generation_.reset();
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                return;
            }
            last_new_state_ = now;

            const auto state = client->freshState();
            if (!state)
                return;
            publish(*state, hub);
        }
        catch (const std::exception &e)
        {
            LOG(WARNING) << "[SimGimbalRx] exception in process() (suppressed): " << e.what();
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        catch (...)
        {
            LOG(WARNING) << "[SimGimbalRx] unknown exception in process() (suppressed)";
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

private:
    void publish(const link::Sample &state, SimHub &hub)
    {
        const bool session_changed = !last_generation_ || *last_generation_ != state.generation;
        if (session_changed)
        {
            last_generation_ = state.generation;
            reset_remaining_ = kResetHoldPublications;
            LOG(INFO) << "[SimGimbalRx] new simulator session: id=" << state.session_id
                      << " target=" << state.target_robot << "/" << state.target_team
                      << " camera=" << state.image_width << "x" << state.image_height
                      << " (tracker reset requested)";
        }

        const MyColor enemy = enemyColorOf(state.target_team);

        ECSData ecs{};
        ecs.enemy_color = enemy;
        ecs.mode = AimMode::AutoAim;
        ecs.is_start = true;
        ecs.is_ready = true;
        ecs.yaw = state.gimbal.yaw;
        ecs.pitch = state.gimbal.pitch;
        ecs.roll = 0.0;
        ecs.timestamp = hub.toTimestamp(state);
        ecs_pub_->publish(std::make_shared<const ECSData>(ecs));

        ControlSignal control{};
        control.detect_color = enemy;
        control.detect_color_changed = session_changed;
        control.reset_tracker = reset_remaining_ > 0;
        control.rune_enable = false;
        if (reset_remaining_ > 0)
            --reset_remaining_;
        control_pub_->publish(std::make_shared<const ControlSignal>(control));

        if (session_changed)
        {
            RefereeData referee{};
            referee.team_color = enemy == MyColor::Red; // true=蓝方；我方 = 敌方反色
            referee_pub_->publish(std::make_shared<const RefereeData>(referee));
        }

        GimbalState gimbal{};
        gimbal.small_yaw_ready = true;
        gimbal.roll = 0.0;
        gimbal.pitch = state.gimbal.pitch;
        gimbal.small_yaw_abs = state.gimbal.yaw;
        gimbal.big_yaw_abs = state.gimbal.yaw;
        gimbal.small_yaw_rel = 0.0;
        gimbal_pub_->publish(std::make_shared<const GimbalState>(gimbal));
    }

    std::optional<LatestChannel<ECSData>::Publisher> ecs_pub_;
    std::optional<LatestChannel<ControlSignal>::Publisher> control_pub_;
    std::optional<LatestChannel<RefereeData>::Publisher> referee_pub_;
    std::optional<LatestChannel<GimbalState>::Publisher> gimbal_pub_;

    std::optional<std::uint64_t> last_generation_;
    int reset_remaining_ = 0;
    std::chrono::steady_clock::time_point last_new_state_{};
};

} // namespace sim_plugin

REGISTER_PLUGIN("SimGimbalRx", sim_plugin::SimGimbalRx)
