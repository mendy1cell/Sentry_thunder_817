#pragma once
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/decorator_node.h>

#include <algorithm>
#include <cmath>
#include <example_interfaces/msg/bool.hpp>
#include <example_interfaces/msg/float32.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <string>

/**
 * @brief 加速正弦小陀螺的转速曲线（纯函数，不依赖 ROS）。
 *
 * 基准转速在 ramp_time 内从 start_speed 线性升到 end_speed，之后保持 end_speed；
 * 再乘以 (1 + sine_ratio * sin(2*pi*sine_freq*t))。形状和下位机的正弦模式一致
 * （基准 + 25% * sin，1 Hz），区别是基准会随时间升高。
 * 峰值是 end_speed * (1 + sine_ratio)，要小于 fake_vel_transform 的 max_angular，否则峰被截平。
 */
inline double spin_sine_ramp_speed(double elapsed_s, double start_speed, double end_speed,
                                   double ramp_time_s, double sine_ratio, double sine_freq_hz) {
    const double t = std::max(elapsed_s, 0.0);
    const double progress =
        ramp_time_s > 0.0 ? std::min(t / ramp_time_s, 1.0) : 1.0;
    const double base = start_speed + (end_speed - start_speed) * progress;
    const double kTwoPi = 6.283185307179586;
    return base * (1.0 + sine_ratio * std::sin(kTwoPi * sine_freq_hz * t));
}

/**
 * @brief "驻守空闲"心跳：让车在没有导航的时候也能原地小陀螺。
 *
 * fake_vel_transform 只在有新鲜的导航速度指令时才输出，没有就输出全零，小陀螺也被一起清掉。
 * 唯一的例外是 /control/guard_idle=true 持续刷新（250 ms 内）且里程计新鲜：此时允许零平移加旋转。
 * 比赛树里的 GuardWithAttack 发这个心跳，只用 SpinWhile 的树不发，所以原地小陀螺会被丢掉。
 * 注意：这个心跳会把导航速度强制清零，所以只能在原地转的阶段用，边走边转不能用。
 */
class GuardIdleHeartbeat {
   public:
    explicit GuardIdleHeartbeat(const rclcpp::Node::SharedPtr& node)
        : node_(node),
          publisher_(node->create_publisher<example_interfaces::msg::Bool>(
              "/control/guard_idle", rclcpp::QoS(1).reliable())) {}

    /// 每次 tick 调用，内部限速到每 50 ms 一次。
    void refresh() {
        const auto now = node_->now();
        if (!active_ || (now - last_publish_).seconds() >= kPeriodS) {
            publish(true);
            last_publish_ = now;
        }
        active_ = true;
    }

    /// 结束或被打断时调用，撤销许可。
    void release() {
        if (active_) {
            publish(false);
            active_ = false;
        }
    }

   private:
    void publish(bool value) {
        example_interfaces::msg::Bool msg;
        msg.data = value;
        publisher_->publish(msg);
    }

    static constexpr double kPeriodS = 0.05;
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<example_interfaces::msg::Bool>::SharedPtr publisher_;
    bool active_ = false;
    rclcpp::Time last_publish_{0, 0, RCL_ROS_TIME};
};

/**
 * @brief 小陀螺装饰器：子节点运行期间持续发布小陀螺转速，子节点结束或被打断时发布 0。
 *
 * fake_vel_transform 对旋转心跳设置 250 ms 超时。
 * SUCCESS / FAILURE / halt 时仍主动发 0，以便及时停止。
 * 叠加后的角速度由 fake_vel_transform 的 max_angular 钳制。
 *
 * 原地小陀螺要设 hold_position="true"：fake_vel_transform 在没有导航速度指令时会把小陀螺清零，
 * 只有持续收到 /control/guard_idle=true 才允许"零平移加旋转"。hold_position 让本节点在转的时候
 * 每 50 ms 发一次这个心跳，结束或被打断时发 false。边走边转不要开，开了会把导航速度清零。
 *
 * @code{.xml}
 * <SpinWhile spin_speed="1.0">
 *     <GuardWithAttack .../>
 * </SpinWhile>
 * <SpinWhile spin_speed="1.0" hold_position="true">   <!-- 原地转 -->
 *     <Guardian guard_duration="10.0"/>
 * </SpinWhile>
 * @endcode
 */
class SpinWhileNode : public BT::DecoratorNode {
   public:
    SpinWhileNode(const std::string& name, const BT::NodeConfig& config)
        : BT::DecoratorNode(name, config) {
        auto node_result =
            config.blackboard->get<rclcpp::Node::SharedPtr>("node");
        if (!node_result) {
            throw BT::RuntimeError("Missing ROS2 node in blackboard");
        }
        node_ = node_result;

        std::string topic = "/control/spin_cmd";
        getInput("topic_name", topic);
        publisher_ = node_->create_publisher<example_interfaces::msg::Float32>(
            topic, 10);
    }

    static BT::PortsList providedPorts() {
        return {BT::InputPort<double>("spin_speed", "小陀螺转速 (rad/s)"),
                BT::InputPort<bool>("hold_position", false,
                                    "原地小陀螺：同时发 /control/guard_idle 心跳；边走边转不要开"),
                BT::InputPort<std::string>("topic_name", "/control/spin_cmd",
                                           "小陀螺话题")};
    }

    BT::NodeStatus tick() override {
        double speed = 0.0;
        if (!getInput("spin_speed", speed) || !std::isfinite(speed)) {
            throw BT::RuntimeError("SpinWhile: spin_speed 缺失或不是有限值");
        }
        bool hold_position = false;
        getInput("hold_position", hold_position);

        setStatus(BT::NodeStatus::RUNNING);
        // tickWhileRunning 约 100 Hz 推进整棵树。fake_vel_transform 会锁存数值，
        // 所以以 20 Hz 刷新请求，接收方超时自动清零。
        const auto now = node_->now();
        if (!spinning_ || (now - last_publish_).seconds() >= kRepublishPeriodS) {
            publish(static_cast<float>(speed));
            last_publish_ = now;
        }
        if (hold_position) {
            if (!heartbeat_) heartbeat_.emplace(node_);
            heartbeat_->refresh();
        }
        spinning_ = true;

        const BT::NodeStatus child_status = child_node_->executeTick();
        if (child_status == BT::NodeStatus::SUCCESS ||
            child_status == BT::NodeStatus::FAILURE) {
            stopSpin();
            resetChild();
        }
        return child_status;
    }

    void halt() override {
        stopSpin();
        BT::DecoratorNode::halt();
    }

   private:
    void publish(float value) {
        example_interfaces::msg::Float32 msg;
        msg.data = value;
        publisher_->publish(msg);
    }

    void stopSpin() {
        if (spinning_) {
            publish(0.0F);
            spinning_ = false;
        }
        if (heartbeat_) heartbeat_->release();
    }

    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<example_interfaces::msg::Float32>::SharedPtr publisher_;
    std::optional<GuardIdleHeartbeat> heartbeat_;
    static constexpr double kRepublishPeriodS = 0.05;
    bool spinning_ = false;
    rclcpp::Time last_publish_{0, 0, RCL_ROS_TIME};
};

/**
 * @brief 加速正弦小陀螺装饰器：子节点运行期间，转速从 start_speed 升到 end_speed（ramp_time 秒），
 *        并叠加正弦变化；子节点结束或被打断时发布 0。时长由子节点决定（例如 Guardian）。
 *
 * 转速经 /control/spin_cmd 发给 fake_vel_transform，再由硬件桥以恒速模式发给下位机，
 * 所以正弦是在上位机这里算出来的，不依赖下位机的正弦模式。
 * 原地转要设 hold_position="true"，原因见 SpinWhileNode 的注释。
 *
 * @code{.xml}
 * <SpinSineRampWhile start_speed="0.3" end_speed="0.8" ramp_time="20.0"
 *                    sine_ratio="0.25" sine_freq="1.0">
 *     <Guardian guard_duration="20.0"/>
 * </SpinSineRampWhile>
 * @endcode
 */
class SpinSineRampWhileNode : public BT::DecoratorNode {
   public:
    SpinSineRampWhileNode(const std::string& name, const BT::NodeConfig& config)
        : BT::DecoratorNode(name, config) {
        auto node_result =
            config.blackboard->get<rclcpp::Node::SharedPtr>("node");
        if (!node_result) {
            throw BT::RuntimeError("Missing ROS2 node in blackboard");
        }
        node_ = node_result;

        std::string topic = "/control/spin_cmd";
        getInput("topic_name", topic);
        publisher_ = node_->create_publisher<example_interfaces::msg::Float32>(
            topic, 10);
    }

    static BT::PortsList providedPorts() {
        return {BT::InputPort<double>("start_speed", "起始转速 (rad/s)"),
                BT::InputPort<double>("end_speed", "最终转速 (rad/s)"),
                BT::InputPort<double>("ramp_time", "从起始升到最终所用时间 (s)"),
                BT::InputPort<double>("sine_ratio", 0.25, "正弦幅度占基准转速的比例，0 到 1"),
                BT::InputPort<double>("sine_freq", 1.0, "正弦频率 (Hz)"),
                BT::InputPort<bool>("hold_position", false,
                                    "原地小陀螺：同时发 /control/guard_idle 心跳；边走边转不要开"),
                BT::InputPort<std::string>("topic_name", "/control/spin_cmd",
                                           "小陀螺话题")};
    }

    BT::NodeStatus tick() override {
        if (!spinning_) {
            readParams();
            start_time_ = node_->now();
        }

        setStatus(BT::NodeStatus::RUNNING);
        const auto now = node_->now();
        if (!spinning_ || (now - last_publish_).seconds() >= kRepublishPeriodS) {
            publish(static_cast<float>(spin_sine_ramp_speed(
                (now - start_time_).seconds(), start_speed_, end_speed_,
                ramp_time_, sine_ratio_, sine_freq_)));
            last_publish_ = now;
        }
        if (hold_position_) {
            if (!heartbeat_) heartbeat_.emplace(node_);
            heartbeat_->refresh();
        }
        spinning_ = true;

        const BT::NodeStatus child_status = child_node_->executeTick();
        if (child_status == BT::NodeStatus::SUCCESS ||
            child_status == BT::NodeStatus::FAILURE) {
            stopSpin();
            resetChild();
        }
        return child_status;
    }

    void halt() override {
        stopSpin();
        BT::DecoratorNode::halt();
    }

   private:
    void readParams() {
        const bool ok = getInput("start_speed", start_speed_) &&
                        getInput("end_speed", end_speed_) &&
                        getInput("ramp_time", ramp_time_) &&
                        getInput("sine_ratio", sine_ratio_) &&
                        getInput("sine_freq", sine_freq_);
        hold_position_ = false;
        getInput("hold_position", hold_position_);
        if (!ok || !std::isfinite(start_speed_) || !std::isfinite(end_speed_) ||
            !std::isfinite(ramp_time_) || !std::isfinite(sine_ratio_) ||
            !std::isfinite(sine_freq_)) {
            throw BT::RuntimeError("SpinSineRampWhile: 参数缺失或不是有限值");
        }
        if (start_speed_ < 0.0 || end_speed_ < 0.0 || ramp_time_ < 0.0 ||
            sine_ratio_ < 0.0 || sine_ratio_ > 1.0 || sine_freq_ <= 0.0) {
            throw BT::RuntimeError(
                "SpinSineRampWhile: 转速和时间不能为负，sine_ratio 要在 0 到 1，sine_freq 要大于 0");
        }
    }

    void publish(float value) {
        example_interfaces::msg::Float32 msg;
        msg.data = value;
        publisher_->publish(msg);
    }

    void stopSpin() {
        if (spinning_) {
            publish(0.0F);
            spinning_ = false;
        }
        if (heartbeat_) heartbeat_->release();
    }

    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<example_interfaces::msg::Float32>::SharedPtr publisher_;
    static constexpr double kRepublishPeriodS = 0.05;
    double start_speed_ = 0.0, end_speed_ = 0.0, ramp_time_ = 0.0;
    double sine_ratio_ = 0.25, sine_freq_ = 1.0;
    bool hold_position_ = false;
    std::optional<GuardIdleHeartbeat> heartbeat_;
    bool spinning_ = false;
    rclcpp::Time start_time_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_publish_{0, 0, RCL_ROS_TIME};
};
