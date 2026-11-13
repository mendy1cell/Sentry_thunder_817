#pragma once
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/decorator_node.h>

#include <cmath>
#include <example_interfaces/msg/float32.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>

/**
 * @brief 小陀螺装饰器：子节点运行期间持续发布小陀螺转速，子节点结束或被打断时发布 0。
 *
 * fake_vel_transform 对旋转心跳设置 250 ms 超时。
 * SUCCESS / FAILURE / halt 时仍主动发 0，以便及时停止。
 * 叠加后的角速度由 fake_vel_transform 的 max_angular 钳制。
 *
 * @code{.xml}
 * <SpinWhile spin_speed="1.0">
 *     <GuardWithAttack .../>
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
                BT::InputPort<std::string>("topic_name", "/control/spin_cmd",
                                           "小陀螺话题")};
    }

    BT::NodeStatus tick() override {
        double speed = 0.0;
        if (!getInput("spin_speed", speed) || !std::isfinite(speed)) {
            throw BT::RuntimeError("SpinWhile: spin_speed 缺失或不是有限值");
        }

        setStatus(BT::NodeStatus::RUNNING);
        // tickWhileRunning 约 100 Hz 推进整棵树。fake_vel_transform 会锁存数值，
        // 所以以 20 Hz 刷新请求，接收方超时自动清零。
        const auto now = node_->now();
        if (!spinning_ || (now - last_publish_).seconds() >= kRepublishPeriodS) {
            publish(static_cast<float>(speed));
            last_publish_ = now;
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
    }

    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<example_interfaces::msg::Float32>::SharedPtr publisher_;
    static constexpr double kRepublishPeriodS = 0.05;
    bool spinning_ = false;
    rclcpp::Time last_publish_{0, 0, RCL_ROS_TIME};
};
