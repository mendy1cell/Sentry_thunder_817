// SimCommandTx —— 仿真版 SendEncoder + 下位机。
//
// 实车: PlannerControl 的 fire 结果 -> SendEncoder 编 0xA5 -> 串口 -> MCU 在固定周期里
//       用"最近一包 0xA5 + 陀螺仪角"做弹道/提前量/选板/开火判断 -> 云台。
// 仿真: 没有 MCU，这里订阅同样的 fire 结果，按固定周期把它喂给下位机模型
//       (mcu_model: solve_trajectory + auto_aim，移植自 thunder_sentry_new404)，
//       把得到的云台目标角和开火标志写给 rm_aim_sim。
//
// 为什么独立成一个线程组而不是 AttachTo PlannerControl:
//   MCU 的控制周期与视觉帧率无关，目标丢失后仍要保持云台、断流要超时停火。
//   这里以 command_rate_hz 的节拍循环，fire 结果只负责更新"最近一包"，与实车一致。
//
// 不模拟的部分: 0xA5 的字节编码/CRC（直接取 FireResult 里同样的 float 字段）、
// 方言差异（按 sentry/new404 语义: allow_fire 由 PC 给出）、符(0xA6)。

#include <chrono>
#include <optional>
#include <thread>

#include <glog/logging.h>

#include "SendEncoder.hpp"
#include "class_loader.hpp"
#include "plugin_topics.hpp"
#include "sim_hub.hpp"

namespace sim_plugin
{

namespace
{

mcu::VisionPacket toVisionPacket(const FireResult &fire)
{
    mcu::VisionPacket packet;
    packet.tracking = fire.target.tracking;
    packet.allow_fire = fire.target.allow_fire;

    // 0xA5 的 12 维状态顺序: x,y,z,yaw,vx,vy,vz,v_yaw,r1,r2,dz,dz2（target_selector.cpp）
    const auto &s = fire.target.state;
    mcu::TargetState &t = packet.target;
    t.x = s[0];
    t.y = s[1];
    t.z = s[2];
    t.yaw = s[3];
    t.vx = s[4];
    t.vy = s[5];
    t.vz = s[6];
    t.v_yaw = s[7];
    t.r1 = s[8];
    t.r2 = s[9];
    t.dz = s[10];
    t.dz2 = s[11];
    t.armors_num = fire.target.armors_num;
    return packet;
}

} // namespace

class SimCommandTx final : public SendEncoder
{
public:
    void declare(app::Context &context) override
    {
        context.declare_input_buffer<FireResult>(this, plugin_topics::kFire);

        const SimConfig &config = SimHub::instance().configure();
        autoaim_ = mcu::AutoAim(config.mcu);
        period_ = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(1.0 / config.command_rate_hz));
        LOG(INFO) << "[SimCommandTx] declare OK: " << plugin_topics::kFire << " -> simulator command ("
                  << config.command_rate_hz << " Hz, packet_timeout=" << config.packet_timeout
                  << " s). MCU model: thunder_sentry_new404 AutoAimConsole";
    }

    void process(const app::Context &context) override
    {
        try
        {
            if (!fire_input_)
                fire_input_.emplace(context.get_buffer_subscriber<FireResult>(this, plugin_topics::kFire));

            // 固定节拍；落后太多时对齐到当前，避免追赶式连发。
            const auto now = std::chrono::steady_clock::now();
            if (next_tick_ == std::chrono::steady_clock::time_point{} || now - next_tick_ > 5 * period_)
                next_tick_ = now;
            std::this_thread::sleep_until(next_tick_);
            next_tick_ += period_;

            step();
        }
        catch (const std::exception &e)
        {
            const auto now = std::chrono::steady_clock::now();
            if (now - last_warn_ >= std::chrono::seconds(1))
            {
                last_warn_ = now;
                LOG(WARNING) << "[SimCommandTx] exception in process() (suppressed): " << e.what();
            }
        }
        catch (...)
        {
            LOG(WARNING) << "[SimCommandTx] unknown exception in process() (suppressed)";
        }
    }

private:
    void step()
    {
        SimHub &hub = SimHub::instance();
        const SimConfig &config = hub.configure();
        const auto now = std::chrono::steady_clock::now();

        // 1) 吸收最新一包 0xA5（非阻塞；LatestBuffer 弹出即消费，所以自己保存"最近一包"）
        if (const auto fire = fire_input_->try_pop())
        {
            if (fire->mode == AimMode::AutoAim)
            {
                last_packet_ = toVisionPacket(*fire);
                last_packet_time_ = now;
            }
            else
            {
                last_packet_.reset(); // 仿真只有装甲靶，符模式下不输出
            }
        }

        const auto client = hub.client();
        if (!client)
            return;
        const auto state = client->freshState();
        if (!state)
            return; // 断流: 不发指令，仿真看门狗自己停火

        // 会话变化（重置/暂停/换车型）: 丢弃旧目标和下位机记忆
        if (!last_generation_ || *last_generation_ != state->generation)
        {
            last_generation_ = state->generation;
            last_packet_.reset();
            autoaim_.reset();
        }

        // 仿真里弹速/重力以仿真为准（实车是 V0 宏常量）
        if (config.use_sim_weapon)
        {
            mcu::AutoAimConfig current = autoaim_.config();
            current.solver.v0 = static_cast<float>(state->weapon.speed);
            current.solver.gravity = static_cast<float>(state->weapon.gravity);
            autoaim_.setConfig(current);
        }

        // 2) USB 断流等价: 目标包太旧就当没有包
        std::optional<mcu::VisionPacket> packet;
        if (last_packet_ && std::chrono::duration<double>(now - last_packet_time_).count() <= config.packet_timeout)
            packet = last_packet_;

        // 3) 下位机 AutoAimConsole
        const double now_s = std::chrono::duration<double>(now.time_since_epoch()).count();
        const mcu::AutoAimCommand cmd =
            autoaim_.step(packet, mcu::GimbalFeedback{state->gimbal.yaw, state->gimbal.pitch}, now_s);

        client->send(true, cmd.fire, cmd.yaw, cmd.pitch);

        ++sent_;
        if (cmd.fire)
            ++fire_ticks_;
        logIfDue(cmd, *state, packet.has_value());
    }

    void logIfDue(const mcu::AutoAimCommand &cmd, const link::Sample &state, bool have_packet)
    {
        const auto now = std::chrono::steady_clock::now();
        if (now - last_log_ < std::chrono::seconds(1))
            return;
        last_log_ = now;
        LOG(INFO) << "[SimCommandTx] cmds/s=" << (sent_ - last_log_sent_) << " packet=" << (have_packet ? 1 : 0)
                  << " tracking=" << (cmd.tracking ? 1 : 0) << " rear_guide=" << (cmd.rear_guide ? 1 : 0)
                  << " fire=" << (cmd.fire ? 1 : 0) << " aim(yaw=" << cmd.yaw << ", pitch=" << cmd.pitch << ")"
                  << " gimbal(yaw=" << state.gimbal.yaw << ", pitch=" << state.gimbal.pitch << ")"
                  << (cmd.solution ? " face=" : "") << (cmd.solution ? std::to_string(cmd.solution->face_angle) : "")
                  << " fire_ticks=" << fire_ticks_;
        last_log_sent_ = sent_;
    }

    mcu::AutoAim autoaim_;
    std::optional<LatestBuffer<FireResult>::Subscriber> fire_input_;
    std::chrono::steady_clock::duration period_ = std::chrono::milliseconds(10);
    std::chrono::steady_clock::time_point next_tick_{};

    std::optional<mcu::VisionPacket> last_packet_;
    std::chrono::steady_clock::time_point last_packet_time_{};
    std::optional<std::uint64_t> last_generation_;

    std::uint64_t sent_ = 0;
    std::uint64_t last_log_sent_ = 0;
    std::uint64_t fire_ticks_ = 0;
    std::chrono::steady_clock::time_point last_log_{};
    std::chrono::steady_clock::time_point last_warn_{};
};

} // namespace sim_plugin

REGISTER_PLUGIN("SimCommandTx", sim_plugin::SimCommandTx)
